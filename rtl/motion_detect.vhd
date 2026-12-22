-- Background subtraction with an exponential moving average background.
--
-- Background bg is stored per pixel in on-chip BRAM as unsigned Q8.4 (12 bit).
--   mask   = |g - (bg >> 4)| > thresh
--   bg'    = bg + (((g << 4) - bg) >> alpha_shift)       (arithmetic shift = floor)
-- On an "init" frame (after reset or a bg_reset request) bg' = g << 4 and mask = 0.
--
-- tdata in  = {side, g[7:0]}
-- tdata out = {side, g[7:0], mask}
-- The background RAM (bram_banked) has a read latency of RL cycles; pixel data
-- waits in a matching delay line, then bg' is written back to the same address.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.video_pkg.all;

entity motion_detect is
  generic (
    SW    : positive := 24;
    DEPTH : positive := 640 * 360
  );
  port (
    clk          : in  std_logic;
    rst          : in  std_logic;
    thresh       : in  std_logic_vector(7 downto 0);
    alpha_shift  : in  std_logic_vector(3 downto 0);
    bg_reset     : in  std_logic;     -- pulse: next frame re-initialises the background

    s_tdata      : in  std_logic_vector(SW+7 downto 0);
    s_tuser      : in  std_logic;
    s_tlast      : in  std_logic;
    s_tvalid     : in  std_logic;
    s_tready     : out std_logic;

    m_tdata      : out std_logic_vector(SW+8 downto 0);
    m_tuser      : out std_logic;
    m_tlast      : out std_logic;
    m_tvalid     : out std_logic;
    m_tready     : in  std_logic;

    err_overflow : out std_logic      -- frame larger than DEPTH
  );
end entity;

architecture rtl of motion_detect is

  constant AW : positive := clog2(DEPTH);
  constant RL : positive := 4;                          -- bram_banked read latency
  constant L  : natural  := RL - 1;                     -- last stage of the delay line

  -- input side
  signal room         : std_logic;
  signal take         : std_logic;
  signal addr         : unsigned(AW-1 downto 0);
  signal a_now        : unsigned(AW-1 downto 0);        -- address of the current pixel
  signal init_pending : std_logic;                      -- next frame initialises the background
  signal frame_init   : std_logic;                      -- current frame initialises the background
  signal init_now     : std_logic;
  signal full         : std_logic;

  -- delay line matching the RAM latency
  type data_array_t is array (0 to RL-1) of std_logic_vector(SW+7 downto 0);
  type addr_array_t is array (0 to RL-1) of unsigned(AW-1 downto 0);
  signal p_valid, p_user, p_last, p_init : std_logic_vector(0 to RL-1);
  signal p_data                          : data_array_t;
  signal p_addr                          : addr_array_t;

  -- compute
  signal q     : std_logic_vector(11 downto 0);         -- background, unsigned Q8.4
  signal g     : unsigned(7 downto 0);                  -- pixel
  signal dif   : signed(9 downto 0);                    -- g - integer part of bg
  signal mask  : std_logic;
  signal d     : signed(13 downto 0);                   -- (g << 4) - bg, Q9.4 with sign
  signal step  : signed(13 downto 0);
  signal bgn   : std_logic_vector(11 downto 0);         -- new background

  -- output
  signal o_valid, o_user, o_last : std_logic;
  signal o_data                  : std_logic_vector(SW+8 downto 0);
  signal fifo_in, fifo_out       : std_logic_vector(SW+10 downto 0);

begin

  -- Input side -------------------------------------------------------------------------------
  -- The pipeline never stalls (no clock enable on the ~114 BRAMs of the background). Flow   --
  -- control is by credit: a pixel is accepted only while the output FIFO has room for       --
  -- everything that can still be in flight.                                                 --
  -- -------------------------------------------------------------------------------------------
  s_tready <= room;
  take     <= s_tvalid and room;

  a_now    <= (others => '0') when (s_tuser = '1') else addr;
  init_now <= init_pending when (s_tuser = '1') else frame_init;

  frame_position: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        addr         <= (others => '0');
        init_pending <= '1';
        frame_init   <= '1';
        full         <= '0';
        err_overflow <= '0';
      else
        err_overflow <= '0';
        if (bg_reset = '1') then
          init_pending <= '1';
        end if;
        if (take = '1') then
          if (s_tuser = '1') then
            frame_init   <= init_pending or bg_reset;
            init_pending <= '0';
            full         <= '0';
          end if;
          if (a_now = DEPTH - 1) then
            full <= '1';
            addr <= a_now;
          else
            addr <= a_now + 1;
          end if;
          if (s_tuser = '0' and full = '1') then
            err_overflow <= '1';
          end if;
        end if;
      end if;
    end if;
  end process;

  -- Delay line matching the RAM latency -------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  delay_line: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        p_valid <= (others => '0');
      else
        p_valid(0) <= take;
        p_data(0)  <= s_tdata;
        p_user(0)  <= s_tuser;
        p_last(0)  <= s_tlast;
        p_init(0)  <= init_now;
        p_addr(0)  <= a_now;
        for i in 1 to RL-1 loop
          p_valid(i) <= p_valid(i-1);
          p_data(i)  <= p_data(i-1);
          p_user(i)  <= p_user(i-1);
          p_last(i)  <= p_last(i-1);
          p_init(i)  <= p_init(i-1);
          p_addr(i)  <= p_addr(i-1);
        end loop;
      end if;
    end if;
  end process;

  -- Compute ----------------------------------------------------------------------------------
  -- Unsigned operands are zero-extended first and only then read as signed; signed(g) would  --
  -- turn pixels above 127 into negative numbers.                                             --
  -- -------------------------------------------------------------------------------------------
  g    <= unsigned(p_data(L)(7 downto 0));
  dif  <= signed(resize(g, 10)) - signed(resize(unsigned(q(11 downto 4)), 10));
  mask <= not p_init(L) and to_sl(unsigned(abs dif) > unsigned(thresh));

  d    <= signed(resize(g & "0000", 14)) - signed(resize(unsigned(q), 14));
  step <= shift_right(d, to_integer(unsigned(alpha_shift)));        -- signed: arithmetic shift

  new_background: process(all)
    variable sum : signed(13 downto 0);
  begin
    sum := signed(resize(unsigned(q), 14)) + step;                  -- always 0 .. 4095
    if (p_init(L) = '1') then
      bgn <= std_logic_vector(g) & "0000";
    else
      bgn <= std_logic_vector(sum(11 downto 0));
    end if;
  end process;

  u_bg: entity work.bram_banked
    generic map (DEPTH => DEPTH, W => 12)
    port map (
      clk   => clk,
      en    => '1',
      raddr => std_logic_vector(a_now),
      rdata => q,
      we    => p_valid(L),
      waddr => std_logic_vector(p_addr(L)),
      wdata => bgn
    );

  -- Output -----------------------------------------------------------------------------------
  -- Up to RL+2 pixels can be in flight when room drops (room is registered), so the FIFO     --
  -- keeps 8 entries spare.                                                                   --
  -- -------------------------------------------------------------------------------------------
  out_reg: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        o_valid <= '0';
      else
        o_valid <= p_valid(L);
        o_data  <= p_data(L) & mask;
        o_user  <= p_user(L);
        o_last  <= p_last(L);
      end if;
    end if;
  end process;

  fifo_in <= o_user & o_last & o_data;

  u_fifo: entity work.axis_fifo
    generic map (W => SW + 11, DEPTH => 32, SPACE => 8)
    port map (
      clk => clk, rst => rst,
      s_data => fifo_in,  s_valid => o_valid,  room    => room,
      m_data => fifo_out, m_valid => m_tvalid, m_ready => m_tready
    );

  (m_tuser, m_tlast, m_tdata) <= fifo_out;

end architecture;
