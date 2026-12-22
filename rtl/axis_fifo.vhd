-- Small synchronous FIFO (distributed RAM) with a registered "almost empty
-- enough" flag for credit-based flow control.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.video_pkg.all;

entity axis_fifo is
  generic (
    W     : positive := 8;
    DEPTH : positive := 16;       -- power of two
    SPACE : positive := 8         -- room flag: at least SPACE free entries
  );
  port (
    clk     : in  std_logic;
    rst     : in  std_logic;
    s_data  : in  std_logic_vector(W-1 downto 0);
    s_valid : in  std_logic;      -- caller guarantees room (credit)
    room    : out std_logic;
    m_data  : out std_logic_vector(W-1 downto 0);
    m_valid : out std_logic;
    m_ready : in  std_logic
  );
end entity;

architecture rtl of axis_fifo is

  constant AW : positive := clog2(DEPTH);

  type mem_t is array (0 to DEPTH-1) of std_logic_vector(W-1 downto 0);
  signal mem : mem_t;
  attribute ram_style : string;
  attribute ram_style of mem : signal is "distributed";

  signal wp, rp   : unsigned(AW-1 downto 0);
  signal cnt      : unsigned(AW downto 0);    -- 0 .. DEPTH, one bit wider than the pointers
  signal cnt_next : unsigned(AW downto 0);
  signal rd       : std_logic;

begin

  m_valid <= '1' when (cnt /= 0) else '0';
  m_data  <= mem(to_integer(rp));
  rd      <= m_valid and m_ready;

  fill_level: process(all)
  begin
    if (s_valid = '1' and rd = '0') then
      cnt_next <= cnt + 1;
    elsif (s_valid = '0' and rd = '1') then
      cnt_next <= cnt - 1;
    else
      cnt_next <= cnt;
    end if;
  end process;

  mem_write: process(clk)
  begin
    if rising_edge(clk) then
      if (s_valid = '1') then
        mem(to_integer(wp)) <= s_data;
      end if;
    end if;
  end process;

  pointers: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        wp   <= (others => '0');
        rp   <= (others => '0');
        cnt  <= (others => '0');
        room <= '1';
      else
        if (s_valid = '1') then
          wp <= wp + 1;
        end if;
        if (rd = '1') then
          rp <= rp + 1;
        end if;
        cnt  <= cnt_next;
        room <= to_sl(DEPTH - to_integer(cnt_next) >= SPACE);
      end if;
    end if;
  end process;

end architecture;
