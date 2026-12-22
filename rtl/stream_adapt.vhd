-- Adapters between AXI DMA (packet = whole frame, tlast at the end) and
-- AXI4-Stream video (tuser = start of frame, tlast = end of line).
-- Both are combinational on the handshake; the next block registers.

-- DMA MM2S -> video. Generates tuser/tlast from width/height counters and
-- checks that the DMA's tlast lands on the last pixel of the frame.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.video_pkg.all;

entity axis_framer is
  port (
    clk       : in  std_logic;
    rst       : in  std_logic;
    width     : in  std_logic_vector(10 downto 0);
    height    : in  std_logic_vector(10 downto 0);
    s_tdata   : in  std_logic_vector(15 downto 0);
    s_tlast   : in  std_logic;        -- DMA end of packet
    s_tvalid  : in  std_logic;
    s_tready  : out std_logic;
    m_tdata   : out std_logic_vector(15 downto 0);
    m_tuser   : out std_logic;
    m_tlast   : out std_logic;
    m_tvalid  : out std_logic;
    m_tready  : in  std_logic;
    err_short : out std_logic;        -- packet ended before the frame
    err_long  : out std_logic         -- frame ended without end of packet
  );
end entity;

architecture rtl of axis_framer is

  signal x, y     : unsigned(10 downto 0);
  signal eol, eof : std_logic;

begin

  -- 12 bit compares: a size of 0 gives 4095, which the counters never reach
  eol <= to_sl(resize(x, 12) = resize(unsigned(width), 12) - 1);
  eof <= eol and to_sl(resize(y, 12) = resize(unsigned(height), 12) - 1);

  m_tdata  <= s_tdata;
  m_tvalid <= s_tvalid;
  s_tready <= m_tready;
  m_tuser  <= to_sl(x = 0 and y = 0);
  m_tlast  <= eol or s_tlast;         -- an early end of packet also ends the line

  position: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        x         <= (others => '0');
        y         <= (others => '0');
        err_short <= '0';
        err_long  <= '0';
      else
        err_short <= '0';
        err_long  <= '0';
        if (s_tvalid = '1' and m_tready = '1') then
          if (eof = '1' or s_tlast = '1') then
            x         <= (others => '0');
            y         <= (others => '0');
            err_short <= s_tlast and not eof;
            err_long  <= eof and not s_tlast;
          elsif (eol = '1') then
            x <= (others => '0');
            y <= y + 1;
          else
            x <= x + 1;
          end if;
        end if;
      end if;
    end if;
  end process;

end architecture;

-- Video -> DMA S2MM: tlast only on the last pixel of the frame.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.video_pkg.all;

entity axis_eof is
  port (
    clk      : in  std_logic;
    rst      : in  std_logic;
    height   : in  std_logic_vector(10 downto 0);
    s_tdata  : in  std_logic_vector(15 downto 0);
    s_tuser  : in  std_logic;
    s_tlast  : in  std_logic;         -- end of line
    s_tvalid : in  std_logic;
    s_tready : out std_logic;
    m_tdata  : out std_logic_vector(15 downto 0);
    m_tlast  : out std_logic;         -- end of frame
    m_tvalid : out std_logic;
    m_tready : in  std_logic
  );
end entity;

architecture rtl of axis_eof is

  signal y, y_now : unsigned(10 downto 0);

begin

  y_now    <= (others => '0') when (s_tuser = '1') else y;

  m_tdata  <= s_tdata;
  m_tvalid <= s_tvalid;
  s_tready <= m_tready;
  m_tlast  <= s_tlast and to_sl(resize(y_now, 12) = resize(unsigned(height), 12) - 1);

  line_counter: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        y <= (others => '0');
      elsif (s_tvalid = '1' and m_tready = '1') then
        if (m_tlast = '1') then
          y <= (others => '0');
        elsif (s_tlast = '1') then
          y <= y_now + 1;
        else
          y <= y_now;                 -- start of frame clears the count
        end if;
      end if;
    end if;
  end process;

end architecture;
