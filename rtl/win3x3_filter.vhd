-- 3x3 neighbourhood filter on an AXI4-Stream video frame.
--
-- Window generator with two line buffers plus a selectable kernel. Borders are
-- replicated (clamp-to-edge), so the output frame has the same size as the input.
--
-- The frame is walked as (H+1) x (W+1) "steps": steps with r < H and c < W
-- consume one input pixel; steps with r >= 1 and c >= 1 produce output pixel
-- (r-1, c-1). The extra column and row are flush steps that need no input,
-- which is how the right and bottom borders are produced without waiting for
-- the next frame.
--
-- tdata in  = {side[SW-1:0], pix[DW-1:0]}     side travels with the centre pixel
-- tdata out = {side[SW-1:0], result[OW-1:0]}
-- tuser = start of frame, tlast = end of line (AXI4-Stream video convention).
--
-- Pipeline: issue (line-buffer read) -> column/shift -> kernel -> skid.
-- One enable moves the whole pipeline, so a stall freezes every stage, the
-- BRAM read registers included.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.video_pkg.all;

entity win3x3_filter is
  generic (
    DW     : positive := 8;
    SW     : positive := 16;
    OW     : positive := 8;
    KERNEL : string   := "GAUSS";   -- GAUSS, SOBEL, ERODE, DILATE
    MAX_W  : positive := 640
  );
  port (
    clk         : in  std_logic;
    rst         : in  std_logic;
    width       : in  std_logic_vector(10 downto 0);
    height      : in  std_logic_vector(10 downto 0);
    sobel_shift : in  std_logic_vector(1 downto 0);

    s_tdata     : in  std_logic_vector(SW+DW-1 downto 0);
    s_tuser     : in  std_logic;
    s_tlast     : in  std_logic;
    s_tvalid    : in  std_logic;
    s_tready    : out std_logic;

    m_tdata     : out std_logic_vector(SW+OW-1 downto 0);
    m_tuser     : out std_logic;
    m_tlast     : out std_logic;
    m_tvalid    : out std_logic;
    m_tready    : in  std_logic;

    err_sync    : out std_logic;    -- beat dropped while waiting for start of frame
    err_sof     : out std_logic;    -- tuser in the middle of a frame
    err_eol     : out std_logic     -- tlast not at the end of a line
  );
end entity;

architecture rtl of win3x3_filter is

  constant AW : positive := clog2(MAX_W);

  subtype pix_t  is std_logic_vector(DW-1 downto 0);
  subtype side_t is std_logic_vector(SW-1 downto 0);
  type window_t is array (0 to 2, 0 to 2) of pix_t;     -- (row, col), col 2 newest

  -- step counter / issue stage
  signal busy         : std_logic;                      -- '0': waiting for tuser
  signal rs, cs       : unsigned(10 downto 0);          -- step row and column
  signal fw, fh       : unsigned(10 downto 0);          -- frame size, latched at start of frame
  signal cur_w, cur_h : unsigned(10 downto 0);
  signal last_col     : unsigned(11 downto 0);          -- fw - 1
  signal en           : std_logic;
  signal need_in      : std_logic;                      -- this step consumes an input pixel
  signal take         : std_logic;                      -- input beat accepted
  signal fire         : std_logic;                      -- step issued

  -- line buffers
  type lb0_t is array (0 to MAX_W-1) of std_logic_vector(SW+DW-1 downto 0);
  type lb1_t is array (0 to MAX_W-1) of pix_t;
  signal lb0   : lb0_t;                                 -- row r-1 (with side)
  signal lb1   : lb1_t;                                 -- row r-2
  signal lb0_q : std_logic_vector(SW+DW-1 downto 0);
  signal lb1_q : pix_t;
  signal lb_ra : unsigned(AW-1 downto 0);
  attribute ram_style : string;
  attribute ram_style of lb0 : signal is "block";
  attribute ram_style of lb1 : signal is "block";

  -- stage 1: line-buffer outputs next to the incoming pixel
  signal s1_valid, s1_needin : std_logic;
  signal s1_rs, s1_cs        : unsigned(10 downto 0);
  signal s1_pix              : pix_t;
  signal s1_side             : side_t;
  signal s1_rcol             : std_logic;               -- right flush column
  signal top, mid, bot       : pix_t;                   -- new window column
  signal mid_sd              : side_t;

  -- stage 2: window
  signal w                                    : window_t;
  signal sd1, sd2                             : side_t; -- side of window columns 1 and 2
  signal s2_valid, s2_user, s2_last, s2_lclamp : std_logic;

  -- stages A and B: clamped window, kernel
  signal p                       : window_t;
  signal sda, sdb                : side_t;
  signal a_valid, a_user, a_last : std_logic;
  signal b_valid, b_user, b_last : std_logic;
  signal result                  : std_logic_vector(OW-1 downto 0);

  -- output register and skid buffer
  signal o_valid, o_user, o_last : std_logic;
  signal o_data                  : std_logic_vector(SW+OW-1 downto 0);
  signal skid_ready              : std_logic;
  signal skid_in, skid_out       : std_logic_vector(SW+OW+1 downto 0);

begin

  -- Step control ---------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  need_in  <= '1' when (busy = '0' or (rs < fh and cs < fw)) else '0';
  s_tready <= en and need_in;
  take     <= s_tvalid and s_tready;

  issue: process(all)
  begin
    if (busy = '0') then
      fire <= take and s_tuser;     -- a frame starts only with tuser
    elsif (need_in = '1') then
      fire <= take;
    else
      fire <= en;                   -- flush step, no input needed
    end if;
  end process;

  cur_w    <= fw when (busy = '1') else unsigned(width);
  cur_h    <= fh when (busy = '1') else unsigned(height);
  last_col <= resize(fw, 12) - 1;       -- 12 bit: width 0 gives 4095, which no column reaches

  step_counter: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        busy     <= '0';
        rs       <= (others => '0');
        cs       <= (others => '0');
        err_sync <= '0';
        err_sof  <= '0';
        err_eol  <= '0';
      else
        err_sync <= take and not busy and not s_tuser;
        err_sof  <= take and busy and s_tuser;
        if (busy = '1') then
          err_eol <= take and (s_tlast xor to_sl(cs = last_col));
        else
          err_eol <= take and s_tuser and (s_tlast xor to_sl(unsigned(width) = 1));
        end if;

        if (fire = '1') then
          if (busy = '0') then
            busy <= '1';
            fw   <= unsigned(width);
            fh   <= unsigned(height);
          end if;
          if (cs = cur_w) then
            cs <= (others => '0');
            if (rs = cur_h) then
              rs   <= (others => '0');
              busy <= '0';
            else
              rs <= rs + 1;
            end if;
          else
            cs <= cs + 1;
          end if;
        end if;
      end if;
    end if;
  end process;

  -- Line buffers ---------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  lb_ra <= cs(AW-1 downto 0) when (busy = '1') else (others => '0');

  lb_read: process(clk)
  begin
    if rising_edge(clk) then
      if (fire = '1' and (busy = '0' or cs < fw)) then
        lb0_q <= lb0(to_integer(lb_ra));
        lb1_q <= lb1(to_integer(lb_ra));
      end if;
    end if;
  end process;

  lb_write: process(clk)
  begin
    if rising_edge(clk) then
      if (en = '1' and s1_valid = '1' and s1_needin = '1' and s1_rcol = '0') then
        lb0(to_integer(s1_cs(AW-1 downto 0))) <= s1_side & s1_pix;
        lb1(to_integer(s1_cs(AW-1 downto 0))) <= mid;
      end if;
    end if;
  end process;

  -- Stage 1: column vector --------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  stage1: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        s1_valid <= '0';
      elsif (en = '1') then
        s1_valid <= fire;
        if (busy = '1') then
          s1_rs <= rs;
          s1_cs <= cs;
        else
          s1_rs <= (others => '0');
          s1_cs <= (others => '0');
        end if;
        s1_needin <= need_in;
        s1_pix    <= s_tdata(DW-1 downto 0);
        s1_side   <= s_tdata(SW+DW-1 downto DW);
      end if;
    end if;
  end process;

  s1_rcol <= '1' when (s1_cs = fw) else '0';
  mid     <= lb0_q(DW-1 downto 0);
  mid_sd  <= lb0_q(SW+DW-1 downto DW);
  top     <= mid when (s1_rs = 1)  else lb1_q;      -- first output row: replicate upwards
  bot     <= mid when (s1_rs = fh) else s1_pix;     -- flush row: replicate downwards

  -- Stage 2: window shift ---------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  window_shift: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        s2_valid <= '0';
      elsif (en = '1') then
        s2_valid <= s1_valid and to_sl(s1_rs /= 0 and s1_cs /= 0);
        if (s1_valid = '1') then
          for r in 0 to 2 loop
            w(r, 0) <= w(r, 1);
            w(r, 1) <= w(r, 2);
          end loop;
          sd1 <= sd2;
          if (s1_rcol = '0') then       -- right border: keep column 2, i.e. replicate it
            w(0, 2) <= top;
            w(1, 2) <= mid;
            w(2, 2) <= bot;
            sd2     <= mid_sd;
          end if;
          s2_user   <= to_sl(s1_rs = 1 and s1_cs = 1);
          s2_last   <= s1_rcol;
          s2_lclamp <= to_sl(s1_cs = 1);
        end if;
      end if;
    end if;
  end process;

  -- Stage A: clamp the left column, register the window. Stage B: side data and flags that ----
  -- run next to the first kernel register. ----------------------------------------------------
  stage_ab: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        a_valid <= '0';
        b_valid <= '0';
      elsif (en = '1') then
        for r in 0 to 2 loop
          if (s2_lclamp = '1') then
            p(r, 0) <= w(r, 1);
          else
            p(r, 0) <= w(r, 0);
          end if;
          p(r, 1) <= w(r, 1);
          p(r, 2) <= w(r, 2);
        end loop;
        sda     <= sd1;
        a_valid <= s2_valid;
        a_user  <= s2_user;
        a_last  <= s2_last;
        sdb     <= sda;
        b_valid <= a_valid;
        b_user  <= a_user;
        b_last  <= a_last;
      end if;
    end if;
  end process;

  -- Kernels: one register (stage B), then combinational into the output register --------------
  -- -------------------------------------------------------------------------------------------
  g_kernel: if KERNEL = "GAUSS" generate
    constant SWD : positive := DW + 4;              -- 16 * (2^DW - 1) + 8 fits
    signal r0, r1, r2 : unsigned(SWD-1 downto 0);   -- weighted row sums
    signal s          : unsigned(SWD-1 downto 0);

    -- a + 2b + c without overflow
    function row_sum(a, b, c : pix_t) return unsigned is
    begin
      return resize(unsigned(a), SWD) + shift_left(resize(unsigned(b), SWD), 1) + resize(unsigned(c), SWD);
    end function;
  begin
    kernel_reg: process(clk)
    begin
      if rising_edge(clk) then
        if (en = '1') then
          r0 <= row_sum(p(0, 0), p(0, 1), p(0, 2));
          r1 <= row_sum(p(1, 0), p(1, 1), p(1, 2));
          r2 <= row_sum(p(2, 0), p(2, 1), p(2, 2));
        end if;
      end if;
    end process;

    s      <= r0 + shift_left(r1, 1) + r2 + 8;      -- + 8: round half up
    result <= std_logic_vector(resize(shift_right(s, 4), OW));

  elsif KERNEL = "SOBEL" generate
    constant GW : positive := DW + 4;               -- signed, |G| <= 4 * (2^DW - 1)
    signal gx, gy  : signed(GW-1 downto 0);
    signal mag, sh : unsigned(GW downto 0);

    -- a + 2b + c, zero-extended before it becomes signed
    function side_sum(a, b, c : pix_t) return signed is
    begin
      return signed(resize(unsigned(a), GW) + shift_left(resize(unsigned(b), GW), 1) + resize(unsigned(c), GW));
    end function;
  begin
    kernel_reg: process(clk)
    begin
      if rising_edge(clk) then
        if (en = '1') then
          gx <= side_sum(p(0, 2), p(1, 2), p(2, 2)) - side_sum(p(0, 0), p(1, 0), p(2, 0));
          gy <= side_sum(p(2, 0), p(2, 1), p(2, 2)) - side_sum(p(0, 0), p(0, 1), p(0, 2));
        end if;
      end if;
    end process;

    mag    <= resize(unsigned(abs gx), GW + 1) + resize(unsigned(abs gy), GW + 1);
    sh     <= shift_right(mag, to_integer(unsigned(sobel_shift)));
    result <= (others => '1') when (sh(GW downto OW) /= 0) else std_logic_vector(sh(OW-1 downto 0));

  elsif KERNEL = "ERODE" generate
    signal r0, r1, r2 : pix_t;
  begin
    kernel_reg: process(clk)
    begin
      if rising_edge(clk) then
        if (en = '1') then
          r0 <= p(0, 0) and p(0, 1) and p(0, 2);
          r1 <= p(1, 0) and p(1, 1) and p(1, 2);
          r2 <= p(2, 0) and p(2, 1) and p(2, 2);
        end if;
      end if;
    end process;

    result <= std_logic_vector(resize(unsigned(r0 and r1 and r2), OW));

  else generate                                     -- DILATE
    signal r0, r1, r2 : pix_t;
  begin
    kernel_reg: process(clk)
    begin
      if rising_edge(clk) then
        if (en = '1') then
          r0 <= p(0, 0) or p(0, 1) or p(0, 2);
          r1 <= p(1, 0) or p(1, 1) or p(1, 2);
          r2 <= p(2, 0) or p(2, 1) or p(2, 2);
        end if;
      end if;
    end process;

    result <= std_logic_vector(resize(unsigned(r0 or r1 or r2), OW));
  end generate;

  -- Output register and skid buffer -----------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  en <= not o_valid or skid_ready;

  out_reg: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        o_valid <= '0';
      elsif (en = '1') then
        o_valid <= b_valid;
        o_data  <= sdb & result;
        o_user  <= b_user;
        o_last  <= b_last;
      end if;
    end if;
  end process;

  skid_in <= o_user & o_last & o_data;

  u_skid: entity work.axis_skid
    generic map (W => SW + OW + 2)
    port map (
      clk => clk, rst => rst,
      s_data => skid_in,  s_valid => o_valid,  s_ready => skid_ready,
      m_data => skid_out, m_valid => m_tvalid, m_ready => m_tready
    );

  (m_tuser, m_tlast, m_tdata) <= skid_out;

end architecture;
