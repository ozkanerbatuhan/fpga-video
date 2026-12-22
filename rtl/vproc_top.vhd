-- Video processing pipeline, AXI DMA in / AXI DMA out, AXI4-Lite control.
--
--   DMA MM2S -> framer -> luma -> gauss -> sobel -> motion -> erode -> dilate
--            -> dilate -> ccl (boxes) -> overlay -> eof -> DMA S2MM
--
-- Side data accumulates along the chain so every stage sees the pixels it
-- needs at the same frame position without separate delay lines:
--   luma    {orig16, y}
--   gauss   {orig16, g}
--   sobel   {orig16, g, sb}
--   motion  {orig16, sb, g, mraw}
--   morph   {orig16, sb, g, mraw, m}
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity vproc_top is
  generic (
    MAX_W     : positive := 640;
    MAX_H     : positive := 360;
    FONT_FILE : string   := "font8x8.mem"
  );
  port (
    clk           : in  std_logic;
    rst           : in  std_logic;

    s_axi_awaddr  : in  std_logic_vector(7 downto 0);
    s_axi_awvalid : in  std_logic;
    s_axi_awready : out std_logic;
    s_axi_wdata   : in  std_logic_vector(31 downto 0);
    s_axi_wstrb   : in  std_logic_vector(3 downto 0);
    s_axi_wvalid  : in  std_logic;
    s_axi_wready  : out std_logic;
    s_axi_bresp   : out std_logic_vector(1 downto 0);
    s_axi_bvalid  : out std_logic;
    s_axi_bready  : in  std_logic;
    s_axi_araddr  : in  std_logic_vector(7 downto 0);
    s_axi_arvalid : in  std_logic;
    s_axi_arready : out std_logic;
    s_axi_rdata   : out std_logic_vector(31 downto 0);
    s_axi_rresp   : out std_logic_vector(1 downto 0);
    s_axi_rvalid  : out std_logic;
    s_axi_rready  : in  std_logic;

    s_axis_tdata  : in  std_logic_vector(15 downto 0);
    s_axis_tlast  : in  std_logic;
    s_axis_tvalid : in  std_logic;
    s_axis_tready : out std_logic;

    m_axis_tdata  : out std_logic_vector(15 downto 0);
    m_axis_tlast  : out std_logic;
    m_axis_tvalid : out std_logic;
    m_axis_tready : in  std_logic
  );
end entity;

architecture rtl of vproc_top is

  constant K : positive := 8;                           -- boxes per frame

  -- register file outputs
  signal mode           : std_logic_vector(2 downto 0);
  signal overlay_en     : std_logic;
  signal bg_reset       : std_logic;
  signal width, height  : std_logic_vector(10 downto 0);
  signal text_x, text_y : std_logic_vector(10 downto 0);
  signal thresh         : std_logic_vector(7 downto 0);
  signal alpha_shift    : std_logic_vector(3 downto 0);
  signal sobel_shift    : std_logic_vector(1 downto 0);
  signal min_area       : std_logic_vector(17 downto 0);
  signal box_color      : std_logic_vector(23 downto 0);
  signal text           : std_logic_vector(127 downto 0);

  -- labelling results
  signal box_x0, box_y0 : std_logic_vector(K*11-1 downto 0);
  signal box_x1, box_y1 : std_logic_vector(K*11-1 downto 0);
  signal box_area       : std_logic_vector(K*18-1 downto 0);
  signal n_boxes        : std_logic_vector(3 downto 0);
  signal n_labels       : std_logic_vector(10 downto 0);
  signal overflow       : std_logic;
  signal ccl_done       : std_logic;

  -- stream wires: _d tdata, _u tuser, _l tlast, _v tvalid, _r tready
  signal f_d  : std_logic_vector(15 downto 0);  signal f_u,  f_l,  f_v,  f_r  : std_logic;  -- framer
  signal l_d  : std_logic_vector(23 downto 0);  signal l_u,  l_l,  l_v,  l_r  : std_logic;  -- luma
  signal g_d  : std_logic_vector(23 downto 0);  signal g_u,  g_l,  g_v,  g_r  : std_logic;  -- gauss
  signal s_d  : std_logic_vector(31 downto 0);  signal s_u,  s_l,  s_v,  s_r  : std_logic;  -- sobel
  signal m_d  : std_logic_vector(32 downto 0);  signal m_u,  m_l,  m_v,  m_r  : std_logic;  -- motion
  signal e_d  : std_logic_vector(33 downto 0);  signal e_u,  e_l,  e_v,  e_r  : std_logic;  -- erode
  signal d1_d : std_logic_vector(33 downto 0);  signal d1_u, d1_l, d1_v, d1_r : std_logic;  -- dilate 1
  signal d2_d : std_logic_vector(33 downto 0);  signal d2_u, d2_l, d2_v, d2_r : std_logic;  -- dilate 2
  signal c_d  : std_logic_vector(33 downto 0);  signal c_u,  c_l,  c_v,  c_r  : std_logic;  -- ccl
  signal o_d  : std_logic_vector(15 downto 0);  signal o_u,  o_l,  o_v,  o_r  : std_logic;  -- overlay

  -- block inputs that rearrange or repeat fields of the previous output
  signal sobel_in  : std_logic_vector(31 downto 0);
  signal motion_in : std_logic_vector(31 downto 0);
  signal erode_in  : std_logic_vector(33 downto 0);

  -- error pulses
  signal err_short, err_long, motion_ovf, ccl_sof : std_logic;
  signal es, ef, ee : std_logic_vector(4 downto 0);     -- sync, sof, eol of the five window filters
  signal err_pulse  : std_logic_vector(6 downto 0);

  -- latency counter
  signal cycle_cnt  : unsigned(31 downto 0);
  signal t_q0, t_q1 : unsigned(31 downto 0);            -- start times of frames in flight
  signal t_n        : unsigned(1 downto 0);             -- number of start times waiting
  signal cyc_last   : unsigned(31 downto 0);
  signal in_sof     : std_logic;
  signal out_eof    : std_logic;
  signal pop        : std_logic;

begin

  u_framer: entity work.axis_framer
    port map (
      clk => clk, rst => rst, width => width, height => height,
      s_tdata => s_axis_tdata, s_tlast => s_axis_tlast, s_tvalid => s_axis_tvalid, s_tready => s_axis_tready,
      m_tdata => f_d, m_tuser => f_u, m_tlast => f_l, m_tvalid => f_v, m_tready => f_r,
      err_short => err_short, err_long => err_long
    );

  u_luma: entity work.luma
    generic map (FMT => "YUYV", IW => 16)
    port map (
      clk => clk, rst => rst,
      s_tdata => f_d, s_tuser => f_u, s_tlast => f_l, s_tvalid => f_v, s_tready => f_r,
      m_tdata => l_d, m_tuser => l_u, m_tlast => l_l, m_tvalid => l_v, m_tready => l_r
    );

  u_gauss: entity work.win3x3_filter
    generic map (DW => 8, SW => 16, OW => 8, KERNEL => "GAUSS", MAX_W => MAX_W)
    port map (
      clk => clk, rst => rst, width => width, height => height, sobel_shift => sobel_shift,
      s_tdata => l_d, s_tuser => l_u, s_tlast => l_l, s_tvalid => l_v, s_tready => l_r,
      m_tdata => g_d, m_tuser => g_u, m_tlast => g_l, m_tvalid => g_v, m_tready => g_r,
      err_sync => es(0), err_sof => ef(0), err_eol => ee(0)
    );

  sobel_in <= g_d & g_d(7 downto 0);                    -- side = {orig16, g}, pixel = g

  u_sobel: entity work.win3x3_filter
    generic map (DW => 8, SW => 24, OW => 8, KERNEL => "SOBEL", MAX_W => MAX_W)
    port map (
      clk => clk, rst => rst, width => width, height => height, sobel_shift => sobel_shift,
      s_tdata => sobel_in, s_tuser => g_u, s_tlast => g_l, s_tvalid => g_v, s_tready => g_r,
      m_tdata => s_d, m_tuser => s_u, m_tlast => s_l, m_tvalid => s_v, m_tready => s_r,
      err_sync => es(1), err_sof => ef(1), err_eol => ee(1)
    );

  -- s_d = {orig16, g8, sb8} -> motion wants {side, g}: side = {orig16, sb8}
  motion_in <= s_d(31 downto 16) & s_d(7 downto 0) & s_d(15 downto 8);

  u_motion: entity work.motion_detect
    generic map (SW => 24, DEPTH => MAX_W * MAX_H)
    port map (
      clk => clk, rst => rst, thresh => thresh, alpha_shift => alpha_shift, bg_reset => bg_reset,
      s_tdata => motion_in, s_tuser => s_u, s_tlast => s_l, s_tvalid => s_v, s_tready => s_r,
      m_tdata => m_d, m_tuser => m_u, m_tlast => m_l, m_tvalid => m_v, m_tready => m_r,
      err_overflow => motion_ovf
    );

  erode_in <= m_d & m_d(0);                             -- the raw mask stays in the side data

  u_erode: entity work.win3x3_filter
    generic map (DW => 1, SW => 33, OW => 1, KERNEL => "ERODE", MAX_W => MAX_W)
    port map (
      clk => clk, rst => rst, width => width, height => height, sobel_shift => sobel_shift,
      s_tdata => erode_in, s_tuser => m_u, s_tlast => m_l, s_tvalid => m_v, s_tready => m_r,
      m_tdata => e_d, m_tuser => e_u, m_tlast => e_l, m_tvalid => e_v, m_tready => e_r,
      err_sync => es(2), err_sof => ef(2), err_eol => ee(2)
    );

  u_dilate1: entity work.win3x3_filter
    generic map (DW => 1, SW => 33, OW => 1, KERNEL => "DILATE", MAX_W => MAX_W)
    port map (
      clk => clk, rst => rst, width => width, height => height, sobel_shift => sobel_shift,
      s_tdata => e_d, s_tuser => e_u, s_tlast => e_l, s_tvalid => e_v, s_tready => e_r,
      m_tdata => d1_d, m_tuser => d1_u, m_tlast => d1_l, m_tvalid => d1_v, m_tready => d1_r,
      err_sync => es(3), err_sof => ef(3), err_eol => ee(3)
    );

  u_dilate2: entity work.win3x3_filter
    generic map (DW => 1, SW => 33, OW => 1, KERNEL => "DILATE", MAX_W => MAX_W)
    port map (
      clk => clk, rst => rst, width => width, height => height, sobel_shift => sobel_shift,
      s_tdata => d1_d, s_tuser => d1_u, s_tlast => d1_l, s_tvalid => d1_v, s_tready => d1_r,
      m_tdata => d2_d, m_tuser => d2_u, m_tlast => d2_l, m_tvalid => d2_v, m_tready => d2_r,
      err_sync => es(4), err_sof => ef(4), err_eol => ee(4)
    );

  u_ccl: entity work.ccl_bbox
    generic map (SW => 33, MAX_W => MAX_W, LW => 11, K => K)
    port map (
      clk => clk, rst => rst, width => width, height => height, min_area => min_area,
      s_tdata => d2_d, s_tuser => d2_u, s_tlast => d2_l, s_tvalid => d2_v, s_tready => d2_r,
      m_tdata => c_d, m_tuser => c_u, m_tlast => c_l, m_tvalid => c_v, m_tready => c_r,
      box_x0 => box_x0, box_y0 => box_y0, box_x1 => box_x1, box_y1 => box_y1, box_area => box_area,
      n_boxes => n_boxes, n_labels => n_labels, overflow => overflow,
      done => ccl_done, err_sof => ccl_sof
    );

  u_overlay: entity work.overlay
    generic map (K => K, FONT_FILE => FONT_FILE)
    port map (
      clk => clk, rst => rst, mode => mode, overlay_en => overlay_en, box_color => box_color,
      text => text, text_x => text_x, text_y => text_y,
      box_x0 => box_x0, box_y0 => box_y0, box_x1 => box_x1, box_y1 => box_y1, n_boxes => n_boxes,
      s_tdata => c_d, s_tuser => c_u, s_tlast => c_l, s_tvalid => c_v, s_tready => c_r,
      m_tdata => o_d, m_tuser => o_u, m_tlast => o_l, m_tvalid => o_v, m_tready => o_r
    );

  u_eof: entity work.axis_eof
    port map (
      clk => clk, rst => rst, height => height,
      s_tdata => o_d, s_tuser => o_u, s_tlast => o_l, s_tvalid => o_v, s_tready => o_r,
      m_tdata => m_axis_tdata, m_tlast => m_axis_tlast, m_tvalid => m_axis_tvalid, m_tready => m_axis_tready
    );

  -- Latency in cycles: first input beat of a frame to last output beat of the ----------------
  -- same frame. The next frame can enter before the current one leaves, so    ----------------
  -- start times wait in a 2-entry queue.                                      ----------------
  in_sof  <= f_v and f_r and f_u;
  out_eof <= m_axis_tvalid and m_axis_tready and m_axis_tlast;
  pop     <= out_eof when (t_n /= 0) else '0';

  latency: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        cycle_cnt <= (others => '0');
        t_n       <= (others => '0');
        cyc_last  <= (others => '0');
      else
        cycle_cnt <= cycle_cnt + 1;
        if (pop = '1') then
          cyc_last <= cycle_cnt - t_q0 + 1;
        end if;

        if (in_sof = '1' and pop = '0') then            -- frame enters
          if (t_n = 0) then
            t_q0 <= cycle_cnt;
          else
            t_q1 <= cycle_cnt;
          end if;
          if (t_n /= 2) then
            t_n <= t_n + 1;
          end if;
        elsif (in_sof = '0' and pop = '1') then         -- frame leaves
          t_q0 <= t_q1;
          t_n  <= t_n - 1;
        elsif (in_sof = '1' and pop = '1') then         -- both in the same cycle
          if (t_n = 1) then
            t_q0 <= cycle_cnt;
          else
            t_q0 <= t_q1;
            t_q1 <= cycle_cnt;
          end if;
        end if;
      end if;
    end if;
  end process;

  err_pulse <= ccl_sof & motion_ovf & (or ee) & (or ef) & (or es) & err_long & err_short;

  u_regs: entity work.vproc_regs
    generic map (K => K)
    port map (
      clk => clk, rst => rst,
      s_axi_awaddr => s_axi_awaddr, s_axi_awvalid => s_axi_awvalid, s_axi_awready => s_axi_awready,
      s_axi_wdata => s_axi_wdata, s_axi_wstrb => s_axi_wstrb,
      s_axi_wvalid => s_axi_wvalid, s_axi_wready => s_axi_wready,
      s_axi_bresp => s_axi_bresp, s_axi_bvalid => s_axi_bvalid, s_axi_bready => s_axi_bready,
      s_axi_araddr => s_axi_araddr, s_axi_arvalid => s_axi_arvalid, s_axi_arready => s_axi_arready,
      s_axi_rdata => s_axi_rdata, s_axi_rresp => s_axi_rresp,
      s_axi_rvalid => s_axi_rvalid, s_axi_rready => s_axi_rready,
      mode => mode, overlay_en => overlay_en, bg_reset => bg_reset, width => width, height => height,
      thresh => thresh, alpha_shift => alpha_shift, sobel_shift => sobel_shift, min_area => min_area,
      box_color => box_color, text_x => text_x, text_y => text_y, text => text,
      box_x0 => box_x0, box_y0 => box_y0, box_x1 => box_x1, box_y1 => box_y1, box_area => box_area,
      n_boxes => n_boxes, n_labels => n_labels, overflow => overflow, frame_done => ccl_done,
      err_pulse => err_pulse, cycles => std_logic_vector(cyc_last)
    );

end architecture;
