-- Parallel video to the ZedBoard ADV7511 (16-bit YCbCr 4:2:2, separate syncs).
-- Outputs are registered in the IOBs on the pixel clock; the pixel clock is
-- forwarded inverted through an ODDR so the ADV7511 samples mid-eye.
--
-- ctrl comes from an AXI GPIO (static, written by software):
--   ctrl(0)          swap the two bytes of the data bus (Y/C lane order)
--   ctrl(4 downto 1) user LEDs LD0..LD3
-- Plain VHDL-93: module reference in the block design, see vproc_axi.vhd.
library ieee;
use ieee.std_logic_1164.all;

entity hdmi_out is
  port (
    pix_clk          : in  std_logic;
    vid_data         : in  std_logic_vector(15 downto 0);   -- {C, Y}
    vid_hsync        : in  std_logic;
    vid_vsync        : in  std_logic;
    vid_active_video : in  std_logic;
    ctrl             : in  std_logic_vector(4 downto 0);
    hd_clk           : out std_logic;
    hd_d             : out std_logic_vector(15 downto 0);
    hd_hsync         : out std_logic;
    hd_vsync         : out std_logic;
    hd_de            : out std_logic;
    led              : out std_logic_vector(3 downto 0)
  );
end entity;

architecture rtl of hdmi_out is

  -- hd_clk is a forwarded clock pin, not a clock interface of the block design.
  -- Vivado honours this attribute only here; in the entity it is ignored.
  attribute X_INTERFACE_IGNORE : string;
  attribute X_INTERFACE_IGNORE of hd_clk : signal is "true";

  -- two-stage synchroniser for the GPIO bits
  signal ctrl_q1, ctrl_q2 : std_logic_vector(4 downto 0);
  attribute ASYNC_REG : string;
  attribute ASYNC_REG of ctrl_q1 : signal is "TRUE";
  attribute ASYNC_REG of ctrl_q2 : signal is "TRUE";

  -- 7-series output DDR register, declared here so no vendor library is needed
  component ODDR
    generic (
      DDR_CLK_EDGE : string := "OPPOSITE_EDGE";
      INIT         : bit    := '0';
      SRTYPE       : string := "SYNC"
    );
    port (
      Q  : out std_logic;
      C  : in  std_logic;
      CE : in  std_logic;
      D1 : in  std_logic;
      D2 : in  std_logic;
      R  : in  std_logic;
      S  : in  std_logic
    );
  end component;

begin

  sync_ctrl: process(pix_clk)
  begin
    if rising_edge(pix_clk) then
      ctrl_q1 <= ctrl;
      ctrl_q2 <= ctrl_q1;
    end if;
  end process;

  led <= ctrl_q2(4 downto 1);

  out_regs: process(pix_clk)
  begin
    if rising_edge(pix_clk) then
      if (ctrl_q2(0) = '1') then
        hd_d <= vid_data(7 downto 0) & vid_data(15 downto 8);
      else
        hd_d <= vid_data;
      end if;
      hd_hsync <= vid_hsync;
      hd_vsync <= vid_vsync;
      hd_de    <= vid_active_video;
    end if;
  end process;

  u_clk: ODDR
    generic map (DDR_CLK_EDGE => "OPPOSITE_EDGE", INIT => '0', SRTYPE => "SYNC")
    port map (Q => hd_clk, C => pix_clk, CE => '1', D1 => '0', D2 => '1', R => '0', S => '0');

end architecture;
