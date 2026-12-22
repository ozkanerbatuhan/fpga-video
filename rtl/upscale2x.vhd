-- 2x nearest-neighbour upscaler for YUYV video (display path, 640x360 -> 1280x720).
--
-- A line is stored as pixel pairs {Y1, Cr, Y0, Cb}; it is then emitted twice,
-- each source pixel twice. Chroma stays 4:2:2-correct: output pixel j uses
-- Y[j/2] and Cb of the pair on even j, Cr on odd j.
-- Two line buffers: the next line is written while the current one is emitted.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.video_pkg.all;

entity upscale2x is
  generic (
    IN_W : positive := 640
  );
  port (
    clk      : in  std_logic;
    rst      : in  std_logic;
    s_tdata  : in  std_logic_vector(15 downto 0);
    s_tuser  : in  std_logic;
    s_tlast  : in  std_logic;
    s_tvalid : in  std_logic;
    s_tready : out std_logic;
    m_tdata  : out std_logic_vector(15 downto 0);
    m_tuser  : out std_logic;
    m_tlast  : out std_logic;
    m_tvalid : out std_logic;
    m_tready : in  std_logic
  );
end entity;

architecture rtl of upscale2x is

  constant PAIRS : positive := IN_W / 2;                -- pixel pairs per line
  constant PW    : positive := clog2(PAIRS);
  constant OW    : positive := clog2(IN_W * 2);

  type line_t is array (0 to PAIRS-1) of std_logic_vector(31 downto 0);
  signal buf0, buf1 : line_t;
  attribute ram_style : string;
  attribute ram_style of buf0 : signal is "block";
  attribute ram_style of buf1 : signal is "block";

  -- write side
  signal wsel     : std_logic;                          -- buffer being written
  signal full     : std_logic_vector(0 to 1);
  signal sof      : std_logic_vector(0 to 1);           -- line in buffer is the first of a frame
  signal wx       : unsigned(10 downto 0);
  signal waddr    : unsigned(PW-1 downto 0);
  signal wdata    : std_logic_vector(31 downto 0);
  signal wr_pair  : std_logic;
  signal even_px  : std_logic_vector(15 downto 0);
  signal line_sof : std_logic;
  signal take     : std_logic;

  -- read side
  signal rsel     : std_logic;                          -- buffer being emitted
  signal active   : std_logic;
  signal en       : std_logic;
  signal issue    : std_logic;
  signal j        : unsigned(OW-1 downto 0);            -- output column
  signal raddr    : unsigned(OW-3 downto 0);
  signal last_j   : std_logic;
  signal pass     : std_logic;                          -- '0': first copy of the line, '1': second
  signal rd_done  : std_logic;                          -- read side releases buffer rsel
  signal q        : std_logic_vector(31 downto 0);

  signal p1_valid, p1_user, p1_last, p1_odd, p1_hi : std_logic;
  signal out_y, out_c : std_logic_vector(7 downto 0);

  -- output register and skid buffer
  signal o_valid, o_user, o_last : std_logic;
  signal o_data                  : std_logic_vector(15 downto 0);
  signal skid_ready              : std_logic;
  signal skid_in, skid_out       : std_logic_vector(17 downto 0);

  -- '0' / '1' as an index into full and sof
  function idx(s : std_logic) return natural is
  begin
    if (s = '1') then
      return 1;
    else
      return 0;
    end if;
  end function;

begin

  -- Write side --------------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  s_tready <= not full(idx(wsel));
  take     <= s_tvalid and s_tready;

  waddr    <= wx(PW downto 1);
  wdata    <= s_tdata & even_px;
  wr_pair  <= take and wx(0) and to_sl(waddr < PAIRS);  -- pixels beyond IN_W are dropped

  line_write: process(clk)
  begin
    if rising_edge(clk) then
      if (wr_pair = '1' and wsel = '0') then
        buf0(to_integer(waddr)) <= wdata;
      end if;
      if (wr_pair = '1' and wsel = '1') then
        buf1(to_integer(waddr)) <= wdata;
      end if;
    end if;
  end process;

  write_control: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        wsel     <= '0';
        full     <= "00";
        wx       <= (others => '0');
        line_sof <= '0';
      else
        if (rd_done = '1') then
          full(idx(rsel)) <= '0';
        end if;
        if (take = '1') then
          if (wx(0) = '0') then
            even_px <= s_tdata;
          end if;
          if (s_tlast = '1') then
            full(idx(wsel)) <= '1';
            sof(idx(wsel))  <= line_sof or s_tuser;
            line_sof        <= '0';
            wsel            <= not wsel;
            wx              <= (others => '0');
          else
            line_sof <= line_sof or s_tuser;
            wx       <= wx + 1;
          end if;
        end if;
      end if;
    end if;
  end process;

  -- Read side ---------------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  active  <= full(idx(rsel));
  last_j  <= to_sl(j = IN_W * 2 - 1);
  issue   <= en and active;
  rd_done <= issue and last_j and pass;
  raddr   <= j(OW-1 downto 2);

  line_read: process(clk)
  begin
    if rising_edge(clk) then
      if (issue = '1') then
        if (rsel = '1') then
          q <= buf1(to_integer(raddr));
        else
          q <= buf0(to_integer(raddr));
        end if;
      end if;
    end if;
  end process;

  read_control: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        rsel <= '0';
        j    <= (others => '0');
        pass <= '0';
      elsif (issue = '1') then
        if (last_j = '1') then
          j    <= (others => '0');
          pass <= not pass;
          if (pass = '1') then
            rsel <= not rsel;
          end if;
        else
          j <= j + 1;
        end if;
      end if;
    end if;
  end process;

  stage1: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        p1_valid <= '0';
      elsif (en = '1') then
        p1_valid <= issue;
        p1_user  <= sof(idx(rsel)) and not pass and to_sl(j = 0);
        p1_last  <= last_j;
        p1_odd   <= j(0);
        p1_hi    <= j(1);
      end if;
    end if;
  end process;

  -- q = {C1(Cr), Y1, C0(Cb), Y0}
  out_y <= q(23 downto 16) when (p1_hi = '1')  else q(7 downto 0);
  out_c <= q(31 downto 24) when (p1_odd = '1') else q(15 downto 8);

  -- Output register and skid buffer -----------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  en <= not o_valid or skid_ready;

  out_reg: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        o_valid <= '0';
      elsif (en = '1') then
        o_valid <= p1_valid;
        o_user  <= p1_user;
        o_last  <= p1_last;
        o_data  <= out_c & out_y;
      end if;
    end if;
  end process;

  skid_in <= o_user & o_last & o_data;

  u_skid: entity work.axis_skid
    generic map (W => 18)
    port map (
      clk => clk, rst => rst,
      s_data => skid_in,  s_valid => o_valid,  s_ready => skid_ready,
      m_data => skid_out, m_valid => m_tvalid, m_ready => m_tready
    );

  (m_tuser, m_tlast, m_tdata) <= skid_out;

end architecture;
