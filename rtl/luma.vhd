-- Luma extraction. Output carries the original pixel as side data.
--   FMT "YUYV": in {C, Y}            -> Y = in[7:0]
--   FMT "RGB" : in {R, B, G} (Xilinx AXI4-Stream video order)
--               Y = ((66R + 129G + 25B + 128) >> 8) + 16   (BT.601, studio range)
-- tdata out = {in, Y}
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity luma is
  generic (
    FMT : string   := "YUYV";     -- YUYV, RGB
    IW  : positive := 16          -- input width: 16 for YUYV, 24 for RGB
  );
  port (
    clk      : in  std_logic;
    rst      : in  std_logic;
    s_tdata  : in  std_logic_vector(IW-1 downto 0);
    s_tuser  : in  std_logic;
    s_tlast  : in  std_logic;
    s_tvalid : in  std_logic;
    s_tready : out std_logic;
    m_tdata  : out std_logic_vector(IW+7 downto 0);
    m_tuser  : out std_logic;
    m_tlast  : out std_logic;
    m_tvalid : out std_logic;
    m_tready : in  std_logic
  );
end entity;

architecture rtl of luma is

  signal yv       : std_logic_vector(7 downto 0);
  signal skid_in  : std_logic_vector(IW+9 downto 0);   -- {tuser, tlast, pixel, Y}
  signal skid_out : std_logic_vector(IW+9 downto 0);

begin

  g_fmt: if FMT = "RGB" generate
    signal r, g, b : unsigned(7 downto 0);
    signal acc     : unsigned(16 downto 0);            -- max 220 * 255 + 128 = 56228
  begin
    g   <= unsigned(s_tdata(7 downto 0));
    b   <= unsigned(s_tdata(15 downto 8));
    r   <= unsigned(s_tdata(23 downto 16));
    -- natural * unsigned(7 downto 0) is 16 bit wide, so extend before adding
    acc <= resize(66 * r, 17) + resize(129 * g, 17) + resize(25 * b, 17) + 128;
    yv  <= std_logic_vector(acc(15 downto 8) + 16);
  else generate
    yv <= s_tdata(7 downto 0);
  end generate;

  skid_in <= s_tuser & s_tlast & s_tdata & yv;

  u_skid: entity work.axis_skid
    generic map (W => IW + 10)
    port map (
      clk => clk, rst => rst,
      s_data => skid_in,  s_valid => s_tvalid, s_ready => s_tready,
      m_data => skid_out, m_valid => m_tvalid, m_ready => m_tready
    );

  (m_tuser, m_tlast, m_tdata) <= skid_out;

end architecture;
