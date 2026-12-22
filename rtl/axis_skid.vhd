-- Two-entry skid buffer (AXI4-Stream register slice).
-- Breaks the combinational tready path: s_ready is a register.
library ieee;
use ieee.std_logic_1164.all;

entity axis_skid is
  generic (
    W : positive := 8
  );
  port (
    clk     : in  std_logic;
    rst     : in  std_logic;
    s_data  : in  std_logic_vector(W-1 downto 0);
    s_valid : in  std_logic;
    s_ready : out std_logic;
    m_data  : out std_logic_vector(W-1 downto 0);
    m_valid : out std_logic;
    m_ready : in  std_logic
  );
end entity;

architecture rtl of axis_skid is

  signal skid       : std_logic_vector(W-1 downto 0);
  signal skid_valid : std_logic;

begin

  s_ready <= not skid_valid;

  skid_reg: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        m_valid    <= '0';
        skid_valid <= '0';
      elsif (m_ready = '1' or m_valid = '0') then
        -- output register is free (or being drained this cycle)
        if (skid_valid = '1') then
          m_data     <= skid;
          m_valid    <= '1';
          skid_valid <= '0';
        else
          m_data  <= s_data;
          m_valid <= s_valid;
        end if;
      elsif (s_valid = '1' and s_ready = '1') then
        -- output stalled: park the incoming beat
        skid       <= s_data;
        skid_valid <= '1';
      end if;
    end if;
  end process;

end architecture;
