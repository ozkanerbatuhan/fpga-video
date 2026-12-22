-- Deep single-clock RAM built from 4K-deep banks with a pipelined read mux.
--
-- A 230 400 x 12 bit memory inferred as one array becomes 12 columns of
-- 32K x 1 cascades (96 BRAM36) with a LUT mux behind un-registered BRAM
-- outputs. Splitting it into 4K banks lets each bank use the BRAM output
-- register and the bank select is a registered 8:1 + 8:1 tree.
--
-- Read latency = 4 enabled cycles: BRAM read, BRAM output register, mux
-- level 1, mux level 2. All read-side registers advance on en only.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.video_pkg.all;

entity bram_banked is
  generic (
    DEPTH : positive := 640 * 360;
    W     : positive := 12;
    BANK  : positive := 4096
  );
  port (
    clk   : in  std_logic;
    en    : in  std_logic;
    raddr : in  std_logic_vector(clog2(DEPTH)-1 downto 0);
    rdata : out std_logic_vector(W-1 downto 0);
    we    : in  std_logic;
    waddr : in  std_logic_vector(clog2(DEPTH)-1 downto 0);
    wdata : in  std_logic_vector(W-1 downto 0)
  );
end entity;

architecture rtl of bram_banked is

  constant AW : positive := clog2(DEPTH);
  constant BW : positive := clog2(BANK);
  constant NB : positive := (DEPTH + BANK - 1) / BANK;    -- number of banks
  constant NG : positive := (NB + 7) / 8;                 -- groups of 8 banks
  constant SW : positive := AW - BW;                      -- bank select width

  subtype word_t is std_logic_vector(W-1 downto 0);
  type word_array_t is array (natural range <>) of word_t;
  type addr_array_t is array (natural range <>) of unsigned(AW-1 downto 0);

  -- Write port: registered twice, the second time once per group of 8 banks,
  -- so no single register drives all ~57 BRAMs spread over the die. A write
  -- lands 2 cycles after it is presented; callers must not read an address
  -- within 2 cycles of writing it.
  signal we1 : std_logic;
  signal wa1 : unsigned(AW-1 downto 0);
  signal wd1 : word_t;
  signal we2 : std_logic_vector(0 to NG-1);
  signal wa2 : addr_array_t(0 to NG-1);
  signal wd2 : word_array_t(0 to NG-1);
  attribute equivalent_register_removal : string;
  attribute equivalent_register_removal of we2 : signal is "no";
  attribute equivalent_register_removal of wa2 : signal is "no";
  attribute equivalent_register_removal of wd2 : signal is "no";

  signal q          : word_array_t(0 to NB-1);            -- BRAM read
  signal qr         : word_array_t(0 to NB-1);            -- BRAM output register
  signal g          : word_array_t(0 to NG-1);            -- mux level 1, one word per group
  signal s1, s2, s3 : unsigned(SW-1 downto 0);            -- bank select, travels with the data

begin

  write_regs: process(clk)
  begin
    if rising_edge(clk) then
      we1 <= we;
      wa1 <= unsigned(waddr);
      wd1 <= wdata;
      for i in 0 to NG-1 loop
        we2(i) <= we1 and to_sl(wa1(AW-1 downto BW+3) = i);
        wa2(i) <= wa1;
        wd2(i) <= wd1;
      end loop;
    end if;
  end process;

  g_bank: for b in 0 to NB-1 generate
    type mem_t is array (0 to BANK-1) of word_t;
    signal mem : mem_t;
    attribute ram_style : string;
    attribute ram_style of mem : signal is "block";
  begin
    bank_ram: process(clk)
    begin
      if rising_edge(clk) then
        if (we2(b / 8) = '1' and wa2(b / 8)(BW+2 downto BW) = b mod 8) then
          mem(to_integer(wa2(b / 8)(BW-1 downto 0))) <= wd2(b / 8);
        end if;
        if (en = '1') then
          q(b)  <= mem(to_integer(unsigned(raddr(BW-1 downto 0))));
          qr(b) <= q(b);
        end if;
      end if;
    end process;
  end generate;

  read_mux: process(clk)
  begin
    if rising_edge(clk) then
      if (en = '1') then
        s1 <= unsigned(raddr(AW-1 downto BW));
        s2 <= s1;
        s3 <= s2;
        -- level 1: 8:1 inside each group (the last group may be partly empty)
        for i in 0 to NG-1 loop
          g(i) <= (others => '0');
          for j in 0 to 7 loop
            if (i * 8 + j < NB) then
              if (s2(2 downto 0) = j) then
                g(i) <= qr(i * 8 + j);
              end if;
            end if;
          end loop;
        end loop;
        -- level 2: select the group
        rdata <= g(to_integer(s3(SW-1 downto 3)));
      end if;
    end if;
  end process;

end architecture;
