-- AXI4-Lite register file of the video pipeline. Map: docs/SPEC.md.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity vproc_regs is
  generic (
    K : positive range 1 to 8 := 8
  );
  port (
    clk           : in  std_logic;
    rst           : in  std_logic;

    -- AXI4-Lite slave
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

    -- control
    mode          : out std_logic_vector(2 downto 0);
    overlay_en    : out std_logic;
    bg_reset      : out std_logic;                          -- 1-cycle pulse
    width         : out std_logic_vector(10 downto 0);
    height        : out std_logic_vector(10 downto 0);
    thresh        : out std_logic_vector(7 downto 0);
    alpha_shift   : out std_logic_vector(3 downto 0);
    sobel_shift   : out std_logic_vector(1 downto 0);
    min_area      : out std_logic_vector(17 downto 0);
    box_color     : out std_logic_vector(23 downto 0);
    text_x        : out std_logic_vector(10 downto 0);
    text_y        : out std_logic_vector(10 downto 0);
    text          : out std_logic_vector(127 downto 0);

    -- status
    box_x0        : in  std_logic_vector(K*11-1 downto 0);
    box_y0        : in  std_logic_vector(K*11-1 downto 0);
    box_x1        : in  std_logic_vector(K*11-1 downto 0);
    box_y1        : in  std_logic_vector(K*11-1 downto 0);
    box_area      : in  std_logic_vector(K*18-1 downto 0);
    n_boxes       : in  std_logic_vector(3 downto 0);
    n_labels      : in  std_logic_vector(10 downto 0);
    overflow      : in  std_logic;
    frame_done    : in  std_logic;
    err_pulse     : in  std_logic_vector(6 downto 0);
    cycles        : in  std_logic_vector(31 downto 0)
  );
end entity;

architecture rtl of vproc_regs is

  subtype word_t is std_logic_vector(31 downto 0);
  type word_array_t is array (natural range <>) of word_t;

  constant VERSION : word_t := x"56500100";

  -- register addresses (byte offsets)
  subtype addr_t is std_logic_vector(7 downto 0);
  constant A_CTRL      : addr_t := x"00";
  constant A_SIZE      : addr_t := x"04";
  constant A_PARAM     : addr_t := x"08";
  constant A_MIN_AREA  : addr_t := x"0C";
  constant A_BOX_COLOR : addr_t := x"10";
  constant A_TEXT_POS  : addr_t := x"14";
  constant A_VERSION   : addr_t := x"18";
  constant A_TEXT0     : addr_t := x"20";
  constant A_TEXT1     : addr_t := x"24";
  constant A_TEXT2     : addr_t := x"28";
  constant A_TEXT3     : addr_t := x"2C";
  constant A_STATUS    : addr_t := x"30";
  constant A_FRAMES    : addr_t := x"34";
  constant A_ERR       : addr_t := x"38";
  constant A_CYCLES    : addr_t := x"3C";
  -- 0x40 .. 0x7F boxes, 0x80 .. 0x9F areas

  -- two 11 bit fields in one word: [26:16] and [10:0]
  function two_fields(hi, lo : std_logic_vector(10 downto 0)) return std_logic_vector is
  begin
    return "00000" & hi & "00000" & lo;
  end function;

  -- write strobes: only the selected bytes change
  function merge(old, data : word_t; strb : std_logic_vector(3 downto 0)) return std_logic_vector is
    variable result : word_t;
  begin
    result := old;
    for i in 0 to 3 loop
      if (strb(i) = '1') then
        result(i*8+7 downto i*8) := data(i*8+7 downto i*8);
      end if;
    end loop;
    return result;
  end function;

  -- write channel: address and data may arrive in any order
  signal aw_ok, w_ok : std_logic;
  signal waddr       : addr_t;
  signal wdata       : word_t;
  signal wstrb       : std_logic_vector(3 downto 0);

  -- registers
  signal r_ctrl, r_size, r_param  : word_t;
  signal r_area, r_color, r_tpos  : word_t;
  signal r_text                   : word_array_t(0 to 3);
  signal err                      : std_logic_vector(6 downto 0);
  signal frames                   : unsigned(31 downto 0);

  -- read channel
  signal raddr      : addr_t;
  signal rd         : word_t;
  signal box_words  : word_array_t(0 to 15);                -- 0x40 .. 0x7F
  signal area_words : word_array_t(0 to 7);                 -- 0x80 .. 0x9F

begin

  mode        <= r_ctrl(2 downto 0);
  overlay_en  <= r_ctrl(4);
  width       <= r_size(10 downto 0);
  height      <= r_size(26 downto 16);
  thresh      <= r_param(7 downto 0);
  alpha_shift <= r_param(11 downto 8);
  sobel_shift <= r_param(17 downto 16);
  min_area    <= r_area(17 downto 0);
  box_color   <= r_color(23 downto 0);
  text_x      <= r_tpos(10 downto 0);
  text_y      <= r_tpos(26 downto 16);
  text        <= r_text(3) & r_text(2) & r_text(1) & r_text(0);

  -- Write channel -----------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  s_axi_awready <= not aw_ok and not s_axi_bvalid;
  s_axi_wready  <= not w_ok  and not s_axi_bvalid;
  s_axi_bresp   <= "00";

  write_channel: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        aw_ok        <= '0';
        w_ok         <= '0';
        s_axi_bvalid <= '0';
        r_ctrl       <= x"00000010";                        -- mode 0, overlay on
        r_size       <= x"01680280";                        -- 360, 640
        r_param      <= x"00010414";                        -- sobel_shift 1, alpha_shift 4, thresh 20
        r_area       <= x"00000028";                        -- 40
        r_color      <= x"00223691";                        -- Cr 34, Cb 54, Y 145
        r_tpos       <= x"00080008";                        -- 8, 8
        r_text       <= (others => (others => '0'));
        bg_reset     <= '0';
        err          <= (others => '0');
        frames       <= (others => '0');
      else
        bg_reset <= '0';
        err      <= err or err_pulse;
        if (frame_done = '1') then
          frames <= frames + 1;
        end if;

        if (s_axi_awvalid = '1' and s_axi_awready = '1') then
          aw_ok <= '1';
          waddr <= s_axi_awaddr(7 downto 2) & "00";
        end if;
        if (s_axi_wvalid = '1' and s_axi_wready = '1') then
          w_ok  <= '1';
          wdata <= s_axi_wdata;
          wstrb <= s_axi_wstrb;
        end if;

        if (aw_ok = '1' and w_ok = '1') then
          aw_ok        <= '0';
          w_ok         <= '0';
          s_axi_bvalid <= '1';
          case waddr is
            when A_CTRL =>
              r_ctrl   <= merge(r_ctrl, wdata, wstrb) and x"00000017";
              bg_reset <= wstrb(1) and wdata(8);
            when A_SIZE      => r_size    <= merge(r_size,    wdata, wstrb);
            when A_PARAM     => r_param   <= merge(r_param,   wdata, wstrb);
            when A_MIN_AREA  => r_area    <= merge(r_area,    wdata, wstrb);
            when A_BOX_COLOR => r_color   <= merge(r_color,   wdata, wstrb);
            when A_TEXT_POS  => r_tpos    <= merge(r_tpos,    wdata, wstrb);
            when A_TEXT0     => r_text(0) <= merge(r_text(0), wdata, wstrb);
            when A_TEXT1     => r_text(1) <= merge(r_text(1), wdata, wstrb);
            when A_TEXT2     => r_text(2) <= merge(r_text(2), wdata, wstrb);
            when A_TEXT3     => r_text(3) <= merge(r_text(3), wdata, wstrb);
            when A_ERR       =>                             -- write 1 to clear; a new error wins
              err <= (err and not wdata(6 downto 0)) or err_pulse;
            when others      => null;
          end case;
        end if;

        if (s_axi_bvalid = '1' and s_axi_bready = '1') then
          s_axi_bvalid <= '0';
        end if;
      end if;
    end if;
  end process;

  -- Read channel ------------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  s_axi_arready <= not s_axi_rvalid;
  s_axi_rresp   <= "00";
  raddr         <= s_axi_araddr(7 downto 2) & "00";

  -- result vectors as words, in address order
  g_box: for i in 0 to 7 generate
    g_used: if i < K generate
      box_words(2*i)   <= two_fields(box_y0(i*11+10 downto i*11), box_x0(i*11+10 downto i*11));
      box_words(2*i+1) <= two_fields(box_y1(i*11+10 downto i*11), box_x1(i*11+10 downto i*11));
      area_words(i)    <= "00000000000000" & box_area(i*18+17 downto i*18);
    else generate
      box_words(2*i)   <= (others => '0');
      box_words(2*i+1) <= (others => '0');
      area_words(i)    <= (others => '0');
    end generate;
  end generate;

  read_mux: process(all)
  begin
    case raddr is
      when A_CTRL      => rd <= r_ctrl;
      when A_SIZE      => rd <= r_size;
      when A_PARAM     => rd <= r_param;
      when A_MIN_AREA  => rd <= r_area;
      when A_BOX_COLOR => rd <= r_color;
      when A_TEXT_POS  => rd <= r_tpos;
      when A_VERSION   => rd <= VERSION;
      when A_TEXT0     => rd <= r_text(0);
      when A_TEXT1     => rd <= r_text(1);
      when A_TEXT2     => rd <= r_text(2);
      when A_TEXT3     => rd <= r_text(3);
      when A_STATUS    => rd <= overflow & "0000" & n_labels & x"000" & n_boxes;
      when A_FRAMES    => rd <= std_logic_vector(frames);
      when A_ERR       => rd <= x"000000" & '0' & err;
      when A_CYCLES    => rd <= cycles;
      when others      =>
        if (raddr(7 downto 6) = "01") then                  -- 0x40 .. 0x7F boxes
          rd <= box_words(to_integer(unsigned(raddr(5 downto 2))));
        elsif (raddr(7 downto 5) = "100") then              -- 0x80 .. 0x9F areas
          rd <= area_words(to_integer(unsigned(raddr(4 downto 2))));
        else
          rd <= (others => '0');
        end if;
    end case;
  end process;

  read_channel: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        s_axi_rvalid <= '0';
      elsif (s_axi_arvalid = '1' and s_axi_arready = '1') then
        s_axi_rvalid <= '1';
        s_axi_rdata  <= rd;
      elsif (s_axi_rvalid = '1' and s_axi_rready = '1') then
        s_axi_rvalid <= '0';
      end if;
    end if;
  end process;

end architecture;
