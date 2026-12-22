-- Output stage: mode select, box outlines and a text line on top.
--
-- tdata in  = {orig[15:0], sobel[7:0], gauss[7:0], mask_raw, mask}   (34 bit)
-- tdata out = YUYV word {C, Y}
--
-- Boxes are latched at start of frame, so the boxes drawn on frame n are the
-- ones published by the labelling stage at the end of frame n-1.
-- Box outline is 2 px thick, inside the box. Text: 16 characters, 8x8 font,
-- white; text has priority over boxes, boxes over the image.
--
-- Pipeline: position -> (box hit, font ROM read) -> compose -> skid.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.video_pkg.all;

entity overlay is
  generic (
    K         : positive := 8;
    FONT_FILE : string   := "font8x8.mem"
  );
  port (
    clk        : in  std_logic;
    rst        : in  std_logic;
    mode       : in  std_logic_vector(2 downto 0);
    overlay_en : in  std_logic;
    box_color  : in  std_logic_vector(23 downto 0);      -- {Cr, Cb, Y}
    text       : in  std_logic_vector(127 downto 0);     -- byte i = character i
    text_x     : in  std_logic_vector(10 downto 0);
    text_y     : in  std_logic_vector(10 downto 0);
    box_x0     : in  std_logic_vector(K*11-1 downto 0);
    box_y0     : in  std_logic_vector(K*11-1 downto 0);
    box_x1     : in  std_logic_vector(K*11-1 downto 0);
    box_y1     : in  std_logic_vector(K*11-1 downto 0);
    n_boxes    : in  std_logic_vector(3 downto 0);

    s_tdata    : in  std_logic_vector(33 downto 0);
    s_tuser    : in  std_logic;
    s_tlast    : in  std_logic;
    s_tvalid   : in  std_logic;
    s_tready   : out std_logic;

    m_tdata    : out std_logic_vector(15 downto 0);
    m_tuser    : out std_logic;
    m_tlast    : out std_logic;
    m_tvalid   : out std_logic;
    m_tready   : in  std_logic
  );
end entity;

architecture rtl of overlay is

  subtype byte_t  is std_logic_vector(7 downto 0);
  subtype coord_t is unsigned(10 downto 0);
  type coord_array_t is array (0 to K-1) of coord_t;
  type char_array_t  is array (0 to 15) of byte_t;

  -- Font ROM: 96 characters (ASCII 32..127) x 8 rows, bit 0 = left pixel. The file has
  -- 768 lines; the array is rounded up to the full 10 bit address range.
  type font_t is array (0 to 1023) of byte_t;

  impure function load_font return font_t is
    file f          : std.textio.text open read_mode is FONT_FILE;
    variable l      : std.textio.line;
    variable value  : byte_t;
    variable result : font_t := (others => (others => '0'));
  begin
    for i in 0 to 767 loop
      std.textio.readline(f, l);
      hread(l, value);
      result(i) := value;
    end loop;
    return result;
  end function;

  signal font  : font_t := load_font;
  signal rom_a : unsigned(9 downto 0);
  signal rom_q : byte_t;

  -- stage 0: position, boxes of this frame
  signal en, take       : std_logic;
  signal x, y           : coord_t;
  signal x_now, y_now   : coord_t;
  signal bx0, by0       : coord_array_t;
  signal bx1, by1       : coord_array_t;
  signal bv             : std_logic_vector(0 to K-1);

  -- stage 1: box hit, font ROM
  signal p1_valid, p1_user, p1_last : std_logic;
  signal p1_x, p1_y                 : coord_t;
  signal p1_data                    : std_logic_vector(33 downto 0);
  signal tx, ty         : signed(11 downto 0);           -- position inside the text line
  signal in_text        : std_logic;
  signal chars          : char_array_t;
  signal code           : unsigned(7 downto 0);          -- character under the pixel
  signal glyph_no       : unsigned(7 downto 0);          -- code - 32
  signal printable      : std_logic;
  signal hit            : std_logic;

  -- stage 2: compose
  signal p2_valid, p2_user, p2_last : std_logic;
  signal p2_text, p2_hit, p2_odd    : std_logic;
  signal p2_col                     : unsigned(2 downto 0);
  signal p2_data                    : std_logic_vector(33 downto 0);
  signal orig           : std_logic_vector(15 downto 0);
  signal sobel, gauss   : byte_t;
  signal mask_raw, mask : std_logic;
  signal img_y, img_c   : byte_t;                        -- image before the overlay
  signal out_y, out_c   : byte_t;                        -- image with the overlay
  signal glyph_px       : std_logic;

  -- output register and skid buffer
  signal o_valid, o_user, o_last : std_logic;
  signal o_data                  : std_logic_vector(15 downto 0);
  signal skid_ready              : std_logic;
  signal skid_in, skid_out       : std_logic_vector(17 downto 0);

begin

  s_tready <= en;
  take     <= s_tvalid and en;

  -- Stage 0: position, latch boxes ------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  x_now <= (others => '0') when (s_tuser = '1') else x;
  y_now <= (others => '0') when (s_tuser = '1') else y;

  position: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        x <= (others => '0');
        y <= (others => '0');
      elsif (take = '1') then
        if (s_tlast = '1') then
          x <= (others => '0');
          y <= y_now + 1;
        else
          x <= x_now + 1;
          y <= y_now;
        end if;
      end if;
    end if;
  end process;

  latch_boxes: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        bv <= (others => '0');
      elsif (take = '1' and s_tuser = '1') then
        for i in 0 to K-1 loop
          bx0(i) <= unsigned(box_x0(i*11+10 downto i*11));
          by0(i) <= unsigned(box_y0(i*11+10 downto i*11));
          bx1(i) <= unsigned(box_x1(i*11+10 downto i*11));
          by1(i) <= unsigned(box_y1(i*11+10 downto i*11));
          bv(i)  <= to_sl(i < unsigned(n_boxes));
        end loop;
      end if;
    end if;
  end process;

  stage1: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        p1_valid <= '0';
      elsif (en = '1') then
        p1_valid <= take;
        p1_user  <= s_tuser;
        p1_last  <= s_tlast;
        p1_data  <= s_tdata;
        p1_x     <= x_now;
        p1_y     <= y_now;
      end if;
    end if;
  end process;

  -- Stage 1: box hit, font ROM ----------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  tx      <= signed(resize(p1_x, 12)) - signed(resize(unsigned(text_x), 12));
  ty      <= signed(resize(p1_y, 12)) - signed(resize(unsigned(text_y), 12));
  in_text <= to_sl(tx >= 0 and tx < 128 and ty >= 0 and ty < 8);

  g_chars: for i in 0 to 15 generate
    chars(i) <= text(i*8+7 downto i*8);
  end generate;

  code      <= unsigned(chars(to_integer(unsigned(tx(6 downto 3)))));
  printable <= to_sl(code >= 32 and code <= 127);
  glyph_no  <= code - 32;
  rom_a     <= glyph_no(6 downto 0) & unsigned(ty(2 downto 0));

  font_rom: process(clk)
  begin
    if rising_edge(clk) then
      if (en = '1') then
        rom_q <= font(to_integer(rom_a));
      end if;
    end if;
  end process;

  -- pixel is inside a box but not inside the box shrunk by 2 px. "+ 2" is done in 12 bit,
  -- so it cannot wrap at the right or bottom end of the coordinate range.
  box_hit: process(all)
    variable px, py, x0, y0, x1, y1 : unsigned(11 downto 0);
    variable inside, inner          : boolean;
  begin
    hit <= '0';
    px  := resize(p1_x, 12);
    py  := resize(p1_y, 12);
    for i in 0 to K-1 loop
      x0 := resize(bx0(i), 12);
      y0 := resize(by0(i), 12);
      x1 := resize(bx1(i), 12);
      y1 := resize(by1(i), 12);
      inside := px >= x0 and px <= x1 and py >= y0 and py <= y1;
      inner  := px >= x0 + 2 and px + 2 <= x1 and py >= y0 + 2 and py + 2 <= y1;
      if (bv(i) = '1' and inside and not inner) then
        hit <= '1';
      end if;
    end loop;
  end process;

  stage2: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        p2_valid <= '0';
      elsif (en = '1') then
        p2_valid <= p1_valid;
        p2_user  <= p1_user;
        p2_last  <= p1_last;
        p2_data  <= p1_data;
        p2_text  <= in_text and printable;
        p2_col   <= unsigned(tx(2 downto 0));
        p2_hit   <= hit;
        p2_odd   <= p1_x(0);
      end if;
    end if;
  end process;

  -- Stage 2: compose --------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  orig     <= p2_data(33 downto 18);
  sobel    <= p2_data(17 downto 10);
  gauss    <= p2_data(9 downto 2);
  mask_raw <= p2_data(1);
  mask     <= p2_data(0);

  mode_select: process(all)
  begin
    img_c <= x"80";                                      -- neutral chroma: grey picture
    case mode is
      when "001"  => img_y <= orig(7 downto 0);          -- luma
      when "010"  => img_y <= gauss;
      when "011"  => img_y <= sobel;
      when "100"  => img_y <= (others => mask_raw);
      when "101"  => img_y <= (others => mask);
      when others =>                                     -- 0 and unused codes: original
        img_y <= orig(7 downto 0);
        img_c <= orig(15 downto 8);
    end case;
  end process;

  glyph_px <= p2_text and rom_q(to_integer(p2_col));

  compose: process(all)
  begin
    out_y <= img_y;
    out_c <= img_c;
    if (overlay_en = '1' and glyph_px = '1') then
      out_y <= std_logic_vector(to_unsigned(235, 8));    -- video white
      out_c <= x"80";
    elsif (overlay_en = '1' and p2_hit = '1') then
      out_y <= box_color(7 downto 0);
      if (p2_odd = '1') then
        out_c <= box_color(23 downto 16);                -- odd pixels carry Cr
      else
        out_c <= box_color(15 downto 8);                 -- even pixels carry Cb
      end if;
    end if;
  end process;

  -- Output register and skid buffer -----------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  en <= not o_valid or skid_ready;

  out_reg: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        o_valid <= '0';
      elsif (en = '1') then
        o_valid <= p2_valid;
        o_user  <= p2_user;
        o_last  <= p2_last;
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
