-- Generic stream testbench for every block of the pipeline.
--
-- Settings: tb_args.txt in the simulator's working directory, one KEY=VALUE per
-- line (VHDL has no command line arguments). Missing keys keep their defaults.
--   IN   input file:  one beat per line, "DATA USER LAST" in hex
--   OUT  output file: same format, one line per accepted output beat
--   BOX  boxes file (optional): for ccl/top, one line per published frame:
--        "n_boxes n_labels overflow x0 y0 x1 y1 area ..." (K boxes, decimal)
--
-- Stress: the source drops tvalid between beats with probability (100-PV)%,
-- the sink drops tready with probability (100-PR)%, both random from SEED.
-- Once tvalid is high the beat is held until accepted (AXI4-Stream rule).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.uniform;
use std.textio.all;
use std.env.finish;

entity tb_block is
  generic (
    DUTN : natural := 0;                   -- device under test, see the constants below
    FONT : string  := "font8x8.mem"
  );
end entity;

architecture sim of tb_block is

  constant GAUSS     : natural := 0;
  constant SOBEL     : natural := 1;
  constant ERODE     : natural := 2;
  constant DILATE    : natural := 3;
  constant MOTION    : natural := 4;
  constant CCL       : natural := 5;
  constant OVERLAY   : natural := 6;
  constant LUMA_YUYV : natural := 7;
  constant LUMA_RGB  : natural := 8;
  constant UPSCALE   : natural := 9;
  constant TOP       : natural := 10;

  constant ARGS_FILE  : string := "tb_args.txt";
  constant CLK_PERIOD : time   := 6.734 ns;                  -- 148.5 MHz
  constant K          : positive := 8;

  ---------------------------------------------------------------- settings
  -- value of KEY in tb_args.txt, "" if it is not there
  impure function get_arg(key : string) return string is
    file f     : text;
    variable l : line;
  begin
    file_open(f, ARGS_FILE, read_mode);
    while not endfile(f) loop
      readline(f, l);
      if (l'length > key'length) then
        if (l.all(1 to key'length + 1) = key & "=") then
          file_close(f);
          return l.all(key'length + 2 to l'length);
        end if;
      end if;
    end loop;
    file_close(f);
    return "";
  end function;

  impure function get_int(key : string; fallback : integer) return integer is
    constant value : string := get_arg(key);
  begin
    if (value'length = 0) then
      return fallback;
    else
      return integer'value(value);
    end if;
  end function;

  -- 16 characters, byte i = character i. "_" stands for a blank.
  function to_text(s : string) return std_logic_vector is
    variable result : std_logic_vector(127 downto 0) := (others => '0');
    variable c      : character;
  begin
    for i in 0 to 15 loop
      if (i < s'length) then
        c := s(s'low + i);
        if (c = '_') then
          c := ' ';
        end if;
        result(i*8+7 downto i*8) := std_logic_vector(to_unsigned(character'pos(c), 8));
      end if;
    end loop;
    return result;
  end function;

  type config_t is record
    w, h, thr, alpha, ssh, mina, mode, ovl, tx, ty : natural;
    pv, pr, seed, timeout, obits                   : natural;
    nout, bgreset                                  : integer;                 -- -1: not used
    text_v                                         : std_logic_vector(127 downto 0);
  end record;

  signal cfg : config_t := (
    w => 64, h => 48, thr => 20, alpha => 4, ssh => 1, mina => 40, mode => 0, ovl => 1, tx => 8, ty => 8,
    pv => 100, pr => 100, seed => 1, timeout => 2000000, obits => 64,
    nout => -1, bgreset => -1, text_v => (others => '0'));

  ---------------------------------------------------------------- small helpers
  function slv(value : natural; width : positive) return std_logic_vector is
  begin
    return std_logic_vector(to_unsigned(value, width));
  end function;

  function int(value : std_logic_vector) return natural is
  begin
    return to_integer(unsigned(value));
  end function;

  -- next hexadecimal field of a line, any number of digits; pos moves behind it
  procedure read_hex(l : inout line; pos : inout positive; value : out std_logic_vector) is
    variable v     : unsigned(63 downto 0) := (others => '0');
    variable digit : natural;
  begin
    while pos <= l'length loop
      case l.all(pos) is
        when '0' to '9' => digit := character'pos(l.all(pos)) - character'pos('0');
        when 'a' to 'f' => digit := character'pos(l.all(pos)) - character'pos('a') + 10;
        when others     => exit;
      end case;
      v   := v(59 downto 0) & to_unsigned(digit, 4);
      pos := pos + 1;
    end loop;
    pos   := pos + 1;                                        -- the blank
    value := std_logic_vector(v(value'length-1 downto 0));
  end procedure;

  -- true with a probability of percent / 100
  procedure chance(s1, s2 : inout positive; percent : in natural; result : out boolean) is
    variable r : real;
  begin
    uniform(s1, s2, r);
    result := r * 100.0 < real(percent);
  end procedure;

  ---------------------------------------------------------------- signals
  signal clk : std_logic := '1';
  signal rst : std_logic := '1';

  -- DUT streams (wide; each DUT uses a slice)
  signal s_tdata                     : std_logic_vector(63 downto 0) := (others => '0');
  signal s_tuser, s_tlast, s_tvalid  : std_logic := '0';
  signal s_tready                    : std_logic;
  signal m_tdata                     : std_logic_vector(63 downto 0);
  signal m_tuser, m_tlast, m_tvalid  : std_logic;
  signal m_tready                    : std_logic := '0';

  -- settings as port values
  signal width, height               : std_logic_vector(10 downto 0);
  signal text_x, text_y              : std_logic_vector(10 downto 0);
  signal thresh                      : std_logic_vector(7 downto 0);
  signal alpha_shift                 : std_logic_vector(3 downto 0);
  signal sobel_shift                 : std_logic_vector(1 downto 0);
  signal min_area                    : std_logic_vector(17 downto 0);
  signal mode                        : std_logic_vector(2 downto 0);
  signal overlay_en                  : std_logic;
  signal bg_reset                    : std_logic := '0';

  -- labelling results
  signal box_x0, box_y0              : std_logic_vector(K*11-1 downto 0);
  signal box_x1, box_y1              : std_logic_vector(K*11-1 downto 0);
  signal box_area                    : std_logic_vector(K*18-1 downto 0);
  signal n_boxes                     : std_logic_vector(3 downto 0);
  signal n_labels                    : std_logic_vector(10 downto 0);
  signal overflow, done              : std_logic;

  -- boxes for the overlay test (OVB file)
  signal ov_x0, ov_y0, ov_x1, ov_y1  : std_logic_vector(K*11-1 downto 0) := (others => '0');
  signal ov_n                        : std_logic_vector(3 downto 0) := (others => '0');

  -- AXI4-Lite (top only)
  signal awaddr, araddr              : std_logic_vector(7 downto 0) := (others => '0');
  signal awvalid, wvalid, arvalid    : std_logic := '0';
  signal wdata                       : std_logic_vector(31 downto 0) := (others => '0');
  signal rdata                       : std_logic_vector(31 downto 0);
  signal awready, wready, arready    : std_logic;
  signal bvalid, rvalid              : std_logic;

  -- progress
  signal n_in, n_out                 : natural := 0;
  signal src_done                    : boolean := false;
  signal closing                     : boolean := false;     -- output files are closed, simulation ends

begin

  clk <= not clk after CLK_PERIOD / 2;

  width       <= slv(cfg.w, 11);
  height      <= slv(cfg.h, 11);
  text_x      <= slv(cfg.tx, 11);
  text_y      <= slv(cfg.ty, 11);
  thresh      <= slv(cfg.thr, 8);
  alpha_shift <= slv(cfg.alpha, 4);
  sobel_shift <= slv(cfg.ssh, 2);
  min_area    <= slv(cfg.mina, 18);
  mode        <= slv(cfg.mode, 3);
  overlay_en  <= '1' when (cfg.ovl /= 0) else '0';

  -- Device under test -------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  g_dut: if DUTN = GAUSS generate
    u: entity work.win3x3_filter
      generic map (DW => 8, SW => 16, OW => 8, KERNEL => "GAUSS")
      port map (
        clk => clk, rst => rst, width => width, height => height, sobel_shift => sobel_shift,
        s_tdata => s_tdata(23 downto 0), s_tuser => s_tuser, s_tlast => s_tlast, s_tvalid => s_tvalid, s_tready => s_tready,
        m_tdata => m_tdata(23 downto 0), m_tuser => m_tuser, m_tlast => m_tlast, m_tvalid => m_tvalid, m_tready => m_tready,
        err_sync => open, err_sof => open, err_eol => open
      );

  elsif DUTN = SOBEL generate
    u: entity work.win3x3_filter
      generic map (DW => 8, SW => 16, OW => 8, KERNEL => "SOBEL")
      port map (
        clk => clk, rst => rst, width => width, height => height, sobel_shift => sobel_shift,
        s_tdata => s_tdata(23 downto 0), s_tuser => s_tuser, s_tlast => s_tlast, s_tvalid => s_tvalid, s_tready => s_tready,
        m_tdata => m_tdata(23 downto 0), m_tuser => m_tuser, m_tlast => m_tlast, m_tvalid => m_tvalid, m_tready => m_tready,
        err_sync => open, err_sof => open, err_eol => open
      );

  elsif DUTN = ERODE generate
    u: entity work.win3x3_filter
      generic map (DW => 1, SW => 16, OW => 1, KERNEL => "ERODE")
      port map (
        clk => clk, rst => rst, width => width, height => height, sobel_shift => sobel_shift,
        s_tdata => s_tdata(16 downto 0), s_tuser => s_tuser, s_tlast => s_tlast, s_tvalid => s_tvalid, s_tready => s_tready,
        m_tdata => m_tdata(16 downto 0), m_tuser => m_tuser, m_tlast => m_tlast, m_tvalid => m_tvalid, m_tready => m_tready,
        err_sync => open, err_sof => open, err_eol => open
      );

  elsif DUTN = DILATE generate
    u: entity work.win3x3_filter
      generic map (DW => 1, SW => 16, OW => 1, KERNEL => "DILATE")
      port map (
        clk => clk, rst => rst, width => width, height => height, sobel_shift => sobel_shift,
        s_tdata => s_tdata(16 downto 0), s_tuser => s_tuser, s_tlast => s_tlast, s_tvalid => s_tvalid, s_tready => s_tready,
        m_tdata => m_tdata(16 downto 0), m_tuser => m_tuser, m_tlast => m_tlast, m_tvalid => m_tvalid, m_tready => m_tready,
        err_sync => open, err_sof => open, err_eol => open
      );

  elsif DUTN = MOTION generate
    u: entity work.motion_detect
      generic map (SW => 16, DEPTH => 640 * 360)
      port map (
        clk => clk, rst => rst, thresh => thresh, alpha_shift => alpha_shift, bg_reset => bg_reset,
        s_tdata => s_tdata(23 downto 0), s_tuser => s_tuser, s_tlast => s_tlast, s_tvalid => s_tvalid, s_tready => s_tready,
        m_tdata => m_tdata(24 downto 0), m_tuser => m_tuser, m_tlast => m_tlast, m_tvalid => m_tvalid, m_tready => m_tready,
        err_overflow => open
      );

  elsif DUTN = CCL generate
    u: entity work.ccl_bbox
      generic map (SW => 16, K => K)
      port map (
        clk => clk, rst => rst, width => width, height => height, min_area => min_area,
        s_tdata => s_tdata(16 downto 0), s_tuser => s_tuser, s_tlast => s_tlast, s_tvalid => s_tvalid, s_tready => s_tready,
        m_tdata => m_tdata(16 downto 0), m_tuser => m_tuser, m_tlast => m_tlast, m_tvalid => m_tvalid, m_tready => m_tready,
        box_x0 => box_x0, box_y0 => box_y0, box_x1 => box_x1, box_y1 => box_y1, box_area => box_area,
        n_boxes => n_boxes, n_labels => n_labels, overflow => overflow, done => done, err_sof => open
      );

  elsif DUTN = OVERLAY generate
    u: entity work.overlay
      generic map (K => K, FONT_FILE => FONT)
      port map (
        clk => clk, rst => rst, mode => mode, overlay_en => overlay_en, box_color => x"223691",
        text => cfg.text_v, text_x => text_x, text_y => text_y,
        box_x0 => ov_x0, box_y0 => ov_y0, box_x1 => ov_x1, box_y1 => ov_y1, n_boxes => ov_n,
        s_tdata => s_tdata(33 downto 0), s_tuser => s_tuser, s_tlast => s_tlast, s_tvalid => s_tvalid, s_tready => s_tready,
        m_tdata => m_tdata(15 downto 0), m_tuser => m_tuser, m_tlast => m_tlast, m_tvalid => m_tvalid, m_tready => m_tready
      );

  elsif DUTN = LUMA_YUYV generate
    u: entity work.luma
      generic map (FMT => "YUYV", IW => 16)
      port map (
        clk => clk, rst => rst,
        s_tdata => s_tdata(15 downto 0), s_tuser => s_tuser, s_tlast => s_tlast, s_tvalid => s_tvalid, s_tready => s_tready,
        m_tdata => m_tdata(23 downto 0), m_tuser => m_tuser, m_tlast => m_tlast, m_tvalid => m_tvalid, m_tready => m_tready
      );

  elsif DUTN = LUMA_RGB generate
    u: entity work.luma
      generic map (FMT => "RGB", IW => 24)
      port map (
        clk => clk, rst => rst,
        s_tdata => s_tdata(23 downto 0), s_tuser => s_tuser, s_tlast => s_tlast, s_tvalid => s_tvalid, s_tready => s_tready,
        m_tdata => m_tdata(31 downto 0), m_tuser => m_tuser, m_tlast => m_tlast, m_tvalid => m_tvalid, m_tready => m_tready
      );

  elsif DUTN = UPSCALE generate
    u: entity work.upscale2x
      generic map (IN_W => 640)
      port map (
        clk => clk, rst => rst,
        s_tdata => s_tdata(15 downto 0), s_tuser => s_tuser, s_tlast => s_tlast, s_tvalid => s_tvalid, s_tready => s_tready,
        m_tdata => m_tdata(15 downto 0), m_tuser => m_tuser, m_tlast => m_tlast, m_tvalid => m_tvalid, m_tready => m_tready
      );

  elsif DUTN = TOP generate
    -- DMA-style stream: tlast only at end of frame, no tuser
    u: entity work.vproc_top
      generic map (FONT_FILE => FONT)
      port map (
        clk => clk, rst => rst,
        s_axi_awaddr => awaddr, s_axi_awvalid => awvalid, s_axi_awready => awready,
        s_axi_wdata => wdata, s_axi_wstrb => "1111", s_axi_wvalid => wvalid, s_axi_wready => wready,
        s_axi_bresp => open, s_axi_bvalid => bvalid, s_axi_bready => '1',
        s_axi_araddr => araddr, s_axi_arvalid => arvalid, s_axi_arready => arready,
        s_axi_rdata => rdata, s_axi_rresp => open, s_axi_rvalid => rvalid, s_axi_rready => '1',
        s_axis_tdata => s_tdata(15 downto 0), s_axis_tlast => s_tlast, s_axis_tvalid => s_tvalid, s_axis_tready => s_tready,
        m_axis_tdata => m_tdata(15 downto 0), m_axis_tlast => m_tlast, m_axis_tvalid => m_tvalid, m_axis_tready => m_tready
      );

    m_tuser  <= '0';
    -- the boxes are internal to the pipeline: read them through external names
    done     <= << signal u.ccl_done : std_logic >>;
    box_x0   <= << signal u.box_x0   : std_logic_vector(K*11-1 downto 0) >>;
    box_y0   <= << signal u.box_y0   : std_logic_vector(K*11-1 downto 0) >>;
    box_x1   <= << signal u.box_x1   : std_logic_vector(K*11-1 downto 0) >>;
    box_y1   <= << signal u.box_y1   : std_logic_vector(K*11-1 downto 0) >>;
    box_area <= << signal u.box_area : std_logic_vector(K*18-1 downto 0) >>;
    n_boxes  <= << signal u.n_boxes  : std_logic_vector(3 downto 0) >>;
    n_labels <= << signal u.n_labels : std_logic_vector(10 downto 0) >>;
    overflow <= << signal u.overflow : std_logic >>;
  end generate;

  -- Source ------------------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  source: process
    file f_in          : text;
    file f_ovb         : text;
    variable status    : file_open_status;
    variable l         : line;
    variable pos       : positive;
    variable data      : std_logic_vector(63 downto 0);
    variable user      : std_logic_vector(3 downto 0);
    variable last      : std_logic_vector(3 downto 0);
    variable s1, s2    : positive;                           -- random generator state
    variable go        : boolean;
    variable frame     : natural := 0;
    variable c         : config_t;
    variable n         : natural;
    variable x0, y0, x1, y1 : natural;

    procedure axil_write(addr : std_logic_vector(7 downto 0); value : std_logic_vector(31 downto 0)) is
      variable aw_open, w_open : boolean := true;
    begin
      wait until rising_edge(clk);
      awaddr  <= addr;
      awvalid <= '1';
      wdata   <= value;
      wvalid  <= '1';
      while (aw_open or w_open) loop                         -- the two channels finish independently
        wait until rising_edge(clk);
        if (aw_open and awready = '1') then
          awvalid <= '0';
          aw_open := false;
        end if;
        if (w_open and wready = '1') then
          wvalid <= '0';
          w_open := false;
        end if;
      end loop;
      loop
        wait until rising_edge(clk);
        exit when bvalid = '1';
      end loop;
    end procedure;
  begin
    c.w       := get_int("W", cfg.w);
    c.h       := get_int("H", cfg.h);
    c.thr     := get_int("THR", cfg.thr);
    c.alpha   := get_int("ALPHA", cfg.alpha);
    c.ssh     := get_int("SSH", cfg.ssh);
    c.mina    := get_int("MINA", cfg.mina);
    c.mode    := get_int("MODE", cfg.mode);
    c.ovl     := get_int("OVL", cfg.ovl);
    c.tx      := get_int("TX", cfg.tx);
    c.ty      := get_int("TY", cfg.ty);
    c.pv      := get_int("PV", cfg.pv);
    c.pr      := get_int("PR", cfg.pr);
    c.seed    := get_int("SEED", cfg.seed);
    c.timeout := get_int("TIMEOUT", cfg.timeout);
    c.obits   := get_int("OBITS", cfg.obits);
    c.nout    := get_int("NOUT", cfg.nout);
    c.bgreset := get_int("BGRESET", cfg.bgreset);
    c.text_v  := to_text(get_arg("TEXT"));
    cfg       <= c;
    s1        := c.seed;
    s2        := 1000;

    file_open(status, f_in, get_arg("IN"), read_mode);
    assert status = open_ok report "ERROR: cannot open the input file" severity failure;

    if (get_arg("OVB") /= "") then
      file_open(f_ovb, get_arg("OVB"), read_mode);
      readline(f_ovb, l);
      read(l, n);
      ov_n <= slv(n, 4);
      for i in 0 to n-1 loop
        readline(f_ovb, l);
        read(l, x0);
        read(l, y0);
        read(l, x1);
        read(l, y1);
        ov_x0(i*11+10 downto i*11) <= slv(x0, 11);
        ov_y0(i*11+10 downto i*11) <= slv(y0, 11);
        ov_x1(i*11+10 downto i*11) <= slv(x1, 11);
        ov_y1(i*11+10 downto i*11) <= slv(y1, 11);
      end loop;
      file_close(f_ovb);
    end if;

    for i in 1 to 10 loop
      wait until rising_edge(clk);
    end loop;
    rst <= '0';
    for i in 1 to 5 loop
      wait until rising_edge(clk);
    end loop;

    if (DUTN = TOP) then
      axil_write(x"04", "00000" & height & "00000" & width);
      axil_write(x"08", "00000000000000" & sobel_shift & "0000" & alpha_shift & thresh);
      axil_write(x"0C", "00000000000000" & min_area);
      axil_write(x"10", x"00223691");
      axil_write(x"14", "00000" & text_y & "00000" & text_x);
      axil_write(x"20", cfg.text_v(31 downto 0));
      axil_write(x"24", cfg.text_v(63 downto 32));
      axil_write(x"28", cfg.text_v(95 downto 64));
      axil_write(x"2C", cfg.text_v(127 downto 96));
      axil_write(x"00", x"000000" & "000" & overlay_en & '0' & mode);
    end if;

    while not endfile(f_in) loop
      readline(f_in, l);
      pos := 1;
      read_hex(l, pos, data);
      read_hex(l, pos, user);
      read_hex(l, pos, last);

      -- frame index for an optional background reset request
      if (user(0) = '1') then
        if (frame = cfg.bgreset) then
          if (DUTN = TOP) then
            axil_write(x"00", x"000001" & "000" & overlay_en & '0' & mode);
          else
            wait until rising_edge(clk);
            bg_reset <= '1';
            wait until rising_edge(clk);
            bg_reset <= '0';
          end if;
        end if;
        frame := frame + 1;
      end if;

      loop                                                   -- random gap before the beat
        chance(s1, s2, cfg.pv, go);
        exit when go;
        wait until rising_edge(clk);
      end loop;

      s_tdata  <= data;
      s_tuser  <= user(0);
      s_tlast  <= last(0);
      s_tvalid <= '1';
      loop
        wait until rising_edge(clk);
        exit when s_tready = '1';
      end loop;
      s_tvalid <= '0';
      n_in     <= n_in + 1;
    end loop;

    file_close(f_in);
    src_done <= true;
    wait;
  end process;

  -- Sink --------------------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  sink: process
    file f_out      : text;
    variable status : file_open_status;
    variable l      : line;
    variable s1     : positive;
    variable s2     : positive := 2000;
    variable go     : boolean;
    variable obits  : natural;
    variable mask   : std_logic_vector(63 downto 0) := (others => '0');
  begin
    file_open(status, f_out, get_arg("OUT"), write_mode);
    assert status = open_ok report "ERROR: cannot open the output file" severity failure;
    s1    := get_int("SEED", 1);
    obits := get_int("OBITS", 64);
    for i in mask'range loop
      if (i < obits) then
        mask(i) := '1';                                      -- bits this DUT drives
      end if;
    end loop;

    while not closing loop
      wait until rising_edge(clk);
      chance(s1, s2, cfg.pr, go);
      if (go and rst = '0') then
        m_tready <= '1';
      else
        m_tready <= '0';
      end if;
      if (rst = '0' and m_tvalid = '1' and m_tready = '1') then
        write(l, to_hstring(m_tdata and mask) & ' ' & to_string(m_tuser) & ' ' & to_string(m_tlast));
        writeline(f_out, l);
        n_out <= n_out + 1;
      end if;
    end loop;
    file_close(f_out);
    wait;
  end process;

  -- Boxes -------------------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  boxes: process
    file f_box : text;
    variable l : line;

    procedure field(value : std_logic_vector) is
    begin
      write(l, ' ');
      write(l, int(value));
    end procedure;
  begin
    if (get_arg("BOX") = "") then
      wait;
    end if;
    file_open(f_box, get_arg("BOX"), write_mode);
    while not closing loop
      wait until rising_edge(clk);
      if (rst = '0' and done = '1') then
        write(l, int(n_boxes));
        field(n_labels);
        write(l, ' ' & to_string(overflow));
        for i in 0 to K-1 loop
          field(box_x0(i*11+10 downto i*11));
          field(box_y0(i*11+10 downto i*11));
          field(box_x1(i*11+10 downto i*11));
          field(box_y1(i*11+10 downto i*11));
          field(box_area(i*18+17 downto i*18));
        end loop;
        writeline(f_box, l);
      end if;
    end loop;
    file_close(f_box);
    wait;
  end process;

  -- End of test -------------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  end_of_test: process
    variable idle  : natural := 0;                           -- cycles since the last output beat
    variable value : std_logic_vector(31 downto 0);

    procedure axil_read(addr : in std_logic_vector(7 downto 0); data : out std_logic_vector(31 downto 0)) is
    begin
      wait until rising_edge(clk);
      araddr  <= addr;
      arvalid <= '1';
      loop
        wait until rising_edge(clk);
        exit when arready = '1';
      end loop;
      arvalid <= '0';
      loop
        wait until rising_edge(clk);
        exit when rvalid = '1';
      end loop;
      data := rdata;
    end procedure;

    procedure print(s : string) is
    begin
      write(output, s & LF);
    end procedure;
  begin
    loop
      wait until rising_edge(clk);
      if (m_tvalid = '1' and m_tready = '1') then
        idle := 0;
      else
        idle := idle + 1;
      end if;
      exit when (cfg.nout >= 0 and n_out >= cfg.nout) or (src_done and idle > 20000) or idle > cfg.timeout;
    end loop;

    for i in 1 to 50 loop
      wait until rising_edge(clk);
    end loop;

    if (DUTN = TOP) then
      axil_read(x"38", value);
      print("ERR=" & to_hstring(value));
      axil_read(x"34", value);
      print("FRAMES=" & integer'image(int(value)));
      axil_read(x"3C", value);
      print("CYCLES=" & integer'image(int(value)));
      axil_read(x"18", value);
      print("VERSION=" & to_hstring(value));
    end if;

    closing <= true;                                         -- let the other processes close their files
    for i in 1 to 2 loop
      wait until rising_edge(clk);
    end loop;
    print("TB_DONE in=" & integer'image(n_in) & " out=" & integer'image(n_out));
    finish;
  end process;

end architecture;
