-- Streaming connected-component labelling (8-connected) with bounding boxes.
--
-- Single pass over the binary mask, raster order. Each foreground pixel looks at
-- four already-labelled neighbours (left, up-left, up, up-right). Because of
-- 8-adjacency at most two of them can belong to different components:
--   up /= 0  -> join up               (left, up-left and up-right all touch up)
--   up  = 0  -> join up-right and (left or up-left), merge the two if different
-- Labels live in a union-find parent table (LUTRAM; the larger root is pointed
-- at the smaller one). Per-label box and area live in a BRAM and are merged into
-- the surviving root on every union. At end of frame the roots are scanned and
-- the K largest boxes with area >= min_area are published.
--
-- The block passes the stream through unchanged. It is a multi-cycle state
-- machine (1 cycle per background pixel, about 4-8 per foreground pixel), so it
-- back-pressures upstream; at 25 fps of 640x360 the budget is ~25 cycles/pixel.
-- The next frame's first beat is not accepted until the current frame's boxes
-- are published, so downstream sees frame n's boxes before frame n+1 starts.
--
-- Box order: area descending, then y0, x0, y1, x1 ascending.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.video_pkg.all;

entity ccl_bbox is
  generic (
    SW    : positive := 1;        -- side data passed through with the mask bit
    MAX_W : positive := 640;
    LW    : positive := 11;       -- label width -> 2**LW - 1 provisional labels
    K     : positive := 8
  );
  port (
    clk      : in  std_logic;
    rst      : in  std_logic;
    width    : in  std_logic_vector(10 downto 0);
    height   : in  std_logic_vector(10 downto 0);
    min_area : in  std_logic_vector(17 downto 0);

    s_tdata  : in  std_logic_vector(SW downto 0);     -- {side, mask}
    s_tuser  : in  std_logic;
    s_tlast  : in  std_logic;
    s_tvalid : in  std_logic;
    s_tready : out std_logic;

    m_tdata  : out std_logic_vector(SW downto 0);
    m_tuser  : out std_logic;
    m_tlast  : out std_logic;
    m_tvalid : out std_logic;
    m_tready : in  std_logic;

    -- results of the last completed frame
    box_x0   : out std_logic_vector(K*11-1 downto 0);
    box_y0   : out std_logic_vector(K*11-1 downto 0);
    box_x1   : out std_logic_vector(K*11-1 downto 0);
    box_y1   : out std_logic_vector(K*11-1 downto 0);
    box_area : out std_logic_vector(K*18-1 downto 0);
    n_boxes  : out std_logic_vector(3 downto 0);
    n_labels : out std_logic_vector(LW-1 downto 0);
    overflow : out std_logic;
    done     : out std_logic;                         -- 1-cycle pulse when results update
    err_sof  : out std_logic
  );
end entity;

architecture rtl of ccl_bbox is

  constant MAXL : positive := 2**LW - 1;              -- largest usable label
  constant XW   : positive := clog2(MAX_W);
  constant BW   : positive := 4 * 11 + 18;            -- one box-table word

  subtype coord_t is unsigned(10 downto 0);
  subtype area_t  is unsigned(17 downto 0);
  subtype label_t is unsigned(LW-1 downto 0);         -- 0 = background

  type bbox_t is record
    x0, y0, x1, y1 : coord_t;
    area           : area_t;
  end record;
  type bbox_array_t is array (0 to K-1) of bbox_t;

  -- box <-> memory word {x0, y0, x1, y1, area}
  function pack(b : bbox_t) return std_logic_vector is
  begin
    return std_logic_vector(b.x0 & b.y0 & b.x1 & b.y1 & b.area);
  end function;

  function unpack(v : std_logic_vector(BW-1 downto 0)) return bbox_t is
    variable b : bbox_t;
  begin
    b.x0   := unsigned(v(61 downto 51));
    b.y0   := unsigned(v(50 downto 40));
    b.x1   := unsigned(v(39 downto 29));
    b.y1   := unsigned(v(28 downto 18));
    b.area := unsigned(v(17 downto 0));
    return b;
  end function;

  function min(a, b : coord_t) return coord_t is
  begin
    if (a < b) then
      return a;
    else
      return b;
    end if;
  end function;

  function max(a, b : coord_t) return coord_t is
  begin
    if (a > b) then
      return a;
    else
      return b;
    end if;
  end function;

  -- smallest box around both, areas added
  function bb_union(a, b : bbox_t) return bbox_t is
  begin
    return (x0 => min(a.x0, b.x0), y0 => min(a.y0, b.y0),
            x1 => max(a.x1, b.x1), y1 => max(a.y1, b.y1),
            area => a.area + b.area);
  end function;

  -- true if a comes before b: area descending, then y0, x0, y1, x1 ascending
  function ranks_before(a, b : bbox_t) return boolean is
  begin
    if (a.area /= b.area) then
      return a.area > b.area;
    elsif (a.y0 /= b.y0) then
      return a.y0 < b.y0;
    elsif (a.x0 /= b.x0) then
      return a.x0 < b.x0;
    elsif (a.y1 /= b.y1) then
      return a.y1 < b.y1;
    else
      return a.x1 < b.x1;
    end if;
  end function;

  type state_t is (
    S_PIX, S_DEC, S_FIND_A, S_FIND_B, S_RD, S_RD2, S_UPD, S_MRG_HI, S_MRG_LO, S_MRG_W, S_MRG_UPD,
    S_SCAN0, S_SCAN_RD, S_SCAN_W, S_SCAN_CHK, S_SCAN_INS, S_PUB
  );
  signal st : state_t;

  -- tables, one write port each
  type lb_mem_t  is array (0 to MAX_W-1) of label_t;
  type par_mem_t is array (0 to 2**LW-1) of label_t;
  type bbt_mem_t is array (0 to 2**LW-1) of std_logic_vector(BW-1 downto 0);
  signal lb  : lb_mem_t;                              -- previous-row labels
  signal par : par_mem_t;                             -- union-find parent
  signal bbt : bbt_mem_t;                             -- box and area per label
  attribute ram_style : string;
  attribute ram_style of lb  : signal is "distributed";
  attribute ram_style of par : signal is "distributed";
  attribute ram_style of bbt : signal is "block";

  -- write requests and their registered copies
  signal lb_we,  lb_we_r  : std_logic;
  signal lb_wa,  lb_wa_r  : unsigned(XW-1 downto 0);
  signal lb_wd,  lb_wd_r  : label_t;
  signal par_we, par_we_r : std_logic;
  signal par_wa, par_wa_r : label_t;
  signal par_wd, par_wd_r : label_t;
  signal bb_we,  bb_we_r  : std_logic;
  signal bb_wa,  bb_wa_r  : label_t;
  signal bb_wd,  bb_wd_r  : std_logic_vector(BW-1 downto 0);
  -- box table read port
  signal bb_re            : std_logic;
  signal bb_ra            : label_t;
  signal bb_q, bb_d       : std_logic_vector(BW-1 downto 0);
  signal rd_box           : bbox_t;                   -- bb_d as a record

  -- frame position. x is 0 at every start of frame (it wraps on the last pixel), so
  -- the line-buffer addresses come straight from registers (x, x_p1); only the
  -- row/column flags look at tuser.
  signal x, x_p1, y, fw, fh     : coord_t;
  signal w_now, h_now, y_now    : coord_t;
  signal x_last, y_last, y_zero : std_logic;
  signal row0, col0, eol, eof   : std_logic;
  signal in_frame               : std_logic;
  signal next_l, scan_l         : unsigned(LW downto 0);  -- one bit wider: may reach 2**LW

  -- neighbours
  signal left_r, saved_u        : label_t;
  signal lb_u, lb_ur            : label_t;            -- previous row: above, above right
  signal n_u, n_ur, n_ul, n_l   : label_t;            -- of the pixel at the input
  signal nu_r, nur_r, nul_r, nl_r : label_t;          -- of the current foreground pixel
  signal lft, a0, b0            : label_t;            -- candidates to join

  -- pass-through
  signal skid_ready        : std_logic;
  signal skid_in, skid_out : std_logic_vector(SW+2 downto 0);
  signal take              : std_logic;
  signal label_px          : std_logic;               -- beat belongs to a frame
  signal mask              : std_logic;

  -- current foreground pixel
  signal px, py            : coord_t;
  signal pix_box           : bbox_t;
  signal last_px           : std_logic;
  signal u_cur             : label_t;
  signal ca, cb            : label_t;                 -- candidate labels
  signal ra, rf, root      : label_t;                 -- root of ca, walking pointer, surviving root
  signal lo, hi            : label_t;
  signal par_q             : label_t;
  signal pv                : std_logic;               -- par_q belongs to rf
  signal new_lab, can_new  : std_logic;
  signal fin               : std_logic;               -- pixel finished in this cycle
  signal fin_lab           : label_t;
  signal hi_box            : bbox_t;

  -- top-K list, sorted
  signal k_box             : bbox_array_t;
  signal k_v               : std_logic_vector(0 to K-1);
  signal better, better_r  : std_logic_vector(0 to K-1);
  signal n_valid           : unsigned(3 downto 0);
  signal scan_root         : std_logic;
  signal ins               : std_logic;
  signal cand              : bbox_t;                  -- box to insert

begin

  -- Tables ------------------------------------------------------------------------------------
  -- Writes land one cycle late (registered port): every read of the same entry happens at    --
  -- least two cycles after the write is requested.                                           --
  -- -------------------------------------------------------------------------------------------
  lb_table: process(clk)
  begin
    if rising_edge(clk) then
      lb_we_r <= lb_we;
      lb_wa_r <= lb_wa;
      lb_wd_r <= lb_wd;
      if (lb_we_r = '1') then
        lb(to_integer(lb_wa_r)) <= lb_wd_r;
      end if;
    end if;
  end process;

  par_table: process(clk)
  begin
    if rising_edge(clk) then
      par_we_r <= par_we;
      par_wa_r <= par_wa;
      par_wd_r <= par_wd;
      if (par_we_r = '1') then
        par(to_integer(par_wa_r)) <= par_wd_r;
      end if;
      par_q <= par(to_integer(rf));
    end if;
  end process;

  box_table: process(clk)
  begin
    if rising_edge(clk) then
      bb_we_r <= bb_we;
      bb_wa_r <= bb_wa;
      bb_wd_r <= bb_wd;
      if (bb_we_r = '1') then
        bbt(to_integer(bb_wa_r)) <= bb_wd_r;
      end if;
      if (bb_re = '1') then
        bb_q <= bbt(to_integer(bb_ra));
      end if;
      bb_d <= bb_q;                   -- output register (absorbed into the BRAM)
    end if;
  end process;

  rd_box <= unpack(bb_d);

  -- Frame position and neighbours -------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  w_now <= unsigned(width)  when (s_tuser = '1') else fw;
  h_now <= unsigned(height) when (s_tuser = '1') else fh;
  y_now <= (others => '0')  when (s_tuser = '1') else y;

  row0  <= s_tuser or y_zero;
  col0  <= to_sl(x = 0);
  eol   <= to_sl(unsigned(width) = 1) when (s_tuser = '1') else x_last;
  eof   <= eol and to_sl(unsigned(height) = 1) when (s_tuser = '1') else eol and y_last;

  -- x_p1 is one past the table at the end of a full-width line. That value is never used,
  -- so it is a don't care ('-'): no logic in hardware, no range error in simulation.
  lb_u  <= lb(to_integer(x(XW-1 downto 0)))    when (x(XW-1 downto 0) < MAX_W)    else (others => '-');
  lb_ur <= lb(to_integer(x_p1(XW-1 downto 0))) when (x_p1(XW-1 downto 0) < MAX_W) else (others => '-');

  -- neighbours outside the frame count as background (0)
  n_u   <= lb_u                                when (row0 = '0')                else (others => '0');
  n_ur  <= lb_ur                               when (row0 = '0' and eol = '0')  else (others => '0');
  n_ul  <= saved_u                             when (row0 = '0' and col0 = '0') else (others => '0');
  n_l   <= left_r                              when (col0 = '0')                else (others => '0');

  lft   <= nl_r when (nl_r /= 0) else nul_r;

  a0    <= nu_r  when (nu_r  /= 0) else
           nur_r when (nur_r /= 0) else
           lft;
  b0    <= lft   when (nu_r = 0 and nur_r /= 0) else (others => '0');

  -- Pass-through ------------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  s_tready <= to_sl(st = S_PIX) and skid_ready;
  take     <= s_tvalid and s_tready;
  label_px <= take and (s_tuser or in_frame);         -- beats outside a frame are only passed
  mask     <= s_tdata(0);

  skid_in  <= s_tuser & s_tlast & s_tdata;

  u_skid: entity work.axis_skid
    generic map (W => SW + 3)
    port map (
      clk => clk, rst => rst,
      s_data => skid_in,  s_valid => take,     s_ready => skid_ready,
      m_data => skid_out, m_valid => m_tvalid, m_ready => m_tready
    );

  (m_tuser, m_tlast, m_tdata) <= skid_out;

  -- Current foreground pixel ------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  pix_box <= (x0 => px, y0 => py, x1 => px, y1 => py, area => to_unsigned(1, 18));
  new_lab <= to_sl(ca = 0);
  can_new <= to_sl(next_l <= MAXL);
  lo      <= ra when (ra < rf) else rf;
  hi      <= rf when (ra < rf) else ra;

  fin     <= to_sl(st = S_UPD or st = S_MRG_UPD);
  fin_lab <= root                      when (st /= S_UPD or new_lab = '0') else
             next_l(LW-1 downto 0)     when (can_new = '1') else
             (others => '0');                         -- label table full: treat as background

  -- Top-K compare -----------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  compare: process(all)
    variable count : unsigned(3 downto 0);
  begin
    count := (others => '0');
    for i in 0 to K-1 loop
      better(i) <= not k_v(i) or to_sl(ranks_before(rd_box, k_box(i)));
      if (k_v(i) = '1') then
        count := count + 1;
      end if;
    end loop;
    n_valid <= count;
  end process;

  -- Memory ports ------------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  memory_ports: process(all)
  begin
    lb_we  <= '0';
    lb_wa  <= px(XW-1 downto 0);
    lb_wd  <= fin_lab;
    par_we <= '0';
    par_wa <= hi;
    par_wd <= lo;
    bb_we  <= '0';
    bb_wa  <= root;
    bb_wd  <= pack(bb_union(rd_box, pix_box));
    bb_re  <= '0';
    bb_ra  <= root;

    case st is
      when S_PIX =>
        if (label_px = '1' and mask = '0') then
          lb_we <= '1';
          lb_wa <= x(XW-1 downto 0);
          lb_wd <= (others => '0');
        end if;

      when S_FIND_B =>
        if (pv = '1' and par_q = rf and rf /= ra) then
          par_we <= '1';                              -- union: par(hi) := lo
        end if;

      when S_RD =>
        bb_re <= '1';

      when S_UPD =>
        lb_we <= '1';
        if (new_lab = '0') then
          bb_we <= '1';
        elsif (can_new = '1') then
          par_we <= '1';
          par_wa <= next_l(LW-1 downto 0);
          par_wd <= next_l(LW-1 downto 0);
          bb_we  <= '1';
          bb_wa  <= next_l(LW-1 downto 0);
          bb_wd  <= pack(pix_box);
        end if;

      when S_MRG_HI =>
        bb_re <= '1';
        bb_ra <= hi;

      when S_MRG_LO =>
        bb_re <= '1';

      when S_MRG_UPD =>
        lb_we <= '1';
        bb_we <= '1';
        bb_wd <= pack(bb_union(rd_box, hi_box));      -- hi_box already holds hi + pixel

      when S_SCAN_RD =>
        bb_re <= '1';
        bb_ra <= scan_l(LW-1 downto 0);

      when others =>
        null;
    end case;
  end process;

  -- Control -----------------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  control: process(clk)
  begin
    if rising_edge(clk) then
      if (rst = '1') then
        st       <= S_PIX;
        x        <= (others => '0');
        x_p1     <= to_unsigned(1, 11);
        y        <= (others => '0');
        x_last   <= '0';
        y_last   <= '0';
        y_zero   <= '1';
        in_frame <= '0';
        next_l   <= to_unsigned(1, LW+1);
        scan_l   <= (others => '0');
        n_boxes  <= (others => '0');
        n_labels <= (others => '0');
        overflow <= '0';
        done     <= '0';
        err_sof  <= '0';
        k_v      <= (others => '0');
        box_x0   <= (others => '0');
        box_y0   <= (others => '0');
        box_x1   <= (others => '0');
        box_y1   <= (others => '0');
        box_area <= (others => '0');
      else
        done    <= '0';
        err_sof <= '0';

        if (fin = '1') then                           -- S_UPD and S_MRG_UPD leave from here
          left_r  <= fin_lab;
          saved_u <= u_cur;
          if (last_px = '1') then
            st <= S_SCAN0;
          else
            st <= S_PIX;
          end if;
        end if;

        case st is
          -- one input pixel ------------------------------------------------------------------
          when S_PIX =>
            if (label_px = '1') then
              if (s_tuser = '1') then
                fw       <= unsigned(width);
                fh       <= unsigned(height);
                next_l   <= to_unsigned(1, LW+1);
                overflow <= '0';
                err_sof  <= in_frame;
              end if;
              in_frame <= '1';
              px       <= x;
              py       <= y_now;
              u_cur    <= n_u;
              last_px  <= eof;

              -- next position (x wraps to 0 after the last pixel of a line).
              -- 12 bit compares, so that "size - 1" cannot wrap onto a real position
              if (eol = '1') then
                x      <= (others => '0');
                x_p1   <= to_unsigned(1, 11);
                x_last <= to_sl(w_now = 1);
                y      <= y_now + 1;
                y_zero <= '0';
                y_last <= to_sl(resize(y_now, 12) + 1 = resize(h_now, 12) - 1);
              else
                x      <= x_p1;
                x_p1   <= x_p1 + 1;
                x_last <= to_sl(resize(x_p1, 12) = resize(w_now, 12) - 1);
                y      <= y_now;
                y_zero <= to_sl(y_now = 0);
                y_last <= to_sl(resize(y_now, 12) = resize(h_now, 12) - 1);
              end if;

              if (mask = '0') then
                left_r  <= (others => '0');
                saved_u <= n_u;
                if (eof = '1') then
                  st <= S_SCAN0;
                end if;
              else
                nu_r  <= n_u;
                nur_r <= n_ur;
                nul_r <= n_ul;
                nl_r  <= n_l;
                st    <= S_DEC;
              end if;
            end if;

          -- neighbours registered: pick the two candidates
          when S_DEC =>
            ca <= a0;
            cb <= b0;
            rf <= a0;
            pv <= '0';
            if (a0 = 0) then
              st <= S_UPD;
            else
              st <= S_FIND_A;
            end if;

          -- rf walks up the tree from ca. par_q follows par(rf) one cycle late: pv marks it valid
          when S_FIND_A =>
            if (pv = '0') then
              pv <= '1';
            elsif (par_q = rf) then
              ra <= rf;
              if (cb = 0) then
                root <= rf;
                st   <= S_RD;
              else
                rf <= cb;
                pv <= '0';
                st <= S_FIND_B;
              end if;
            else
              rf <= par_q;
              pv <= '0';
            end if;

          -- rf walks up the tree from cb
          when S_FIND_B =>
            if (pv = '0') then
              pv <= '1';
            elsif (par_q = rf) then
              root <= lo;
              if (rf = ra) then
                st <= S_RD;
              else
                st <= S_MRG_HI;                       -- par(hi) := lo written by memory_ports
              end if;
            else
              rf <= par_q;
              pv <= '0';
            end if;

          -- box table reads take two cycles: BRAM, then the bb_d register
          when S_RD =>                                -- read bbt(root)
            st <= S_RD2;

          when S_RD2 =>
            st <= S_UPD;

          when S_UPD =>
            if (new_lab = '1') then
              if (can_new = '1') then
                next_l <= next_l + 1;
              else
                overflow <= '1';
              end if;
            end if;

          when S_MRG_HI =>                            -- read bbt(hi)
            st <= S_MRG_LO;

          when S_MRG_LO =>                            -- read bbt(lo)
            st <= S_MRG_W;

          when S_MRG_W =>                             -- bb_d = bbt(hi)
            hi_box <= bb_union(rd_box, pix_box);
            st     <= S_MRG_UPD;                      -- next cycle bb_d = bbt(lo)

          when S_MRG_UPD =>
            null;

          -- end of frame: scan the roots, keep the K best --------------------------------------
          when S_SCAN0 =>
            k_v    <= (others => '0');
            scan_l <= to_unsigned(1, LW+1);
            if (next_l = 1) then
              st <= S_PUB;
            else
              st <= S_SCAN_RD;
            end if;

          when S_SCAN_RD =>                           -- read bbt(scan_l)
            scan_root <= to_sl(par(to_integer(scan_l(LW-1 downto 0))) = scan_l(LW-1 downto 0));
            st        <= S_SCAN_W;

          when S_SCAN_W =>
            st <= S_SCAN_CHK;

          when S_SCAN_CHK =>                          -- bb_d = bbt(scan_l): compare, register
            ins      <= scan_root and to_sl(rd_box.area >= unsigned(min_area));
            cand     <= rd_box;
            better_r <= better;
            st       <= S_SCAN_INS;

          when S_SCAN_INS =>
            -- the list is sorted, so better_r is 0..0 1..1: the first '1' takes the new
            -- box, every later entry moves down by one
            if (ins = '1') then
              if (better_r(0) = '1') then
                k_box(0) <= cand;
                k_v(0)   <= '1';
              end if;
              for i in 1 to K-1 loop
                if (better_r(i) = '1') then
                  if (better_r(i-1) = '0') then
                    k_box(i) <= cand;
                    k_v(i)   <= '1';
                  else
                    k_box(i) <= k_box(i-1);
                    k_v(i)   <= k_v(i-1);
                  end if;
                end if;
              end loop;
            end if;
            scan_l <= scan_l + 1;
            if (scan_l + 1 >= next_l) then
              st <= S_PUB;
            else
              st <= S_SCAN_RD;
            end if;

          when S_PUB =>
            for i in 0 to K-1 loop
              if (k_v(i) = '1') then
                box_x0(i*11+10 downto i*11)   <= std_logic_vector(k_box(i).x0);
                box_y0(i*11+10 downto i*11)   <= std_logic_vector(k_box(i).y0);
                box_x1(i*11+10 downto i*11)   <= std_logic_vector(k_box(i).x1);
                box_y1(i*11+10 downto i*11)   <= std_logic_vector(k_box(i).y1);
                box_area(i*18+17 downto i*18) <= std_logic_vector(k_box(i).area);
              else
                box_x0(i*11+10 downto i*11)   <= (others => '0');
                box_y0(i*11+10 downto i*11)   <= (others => '0');
                box_x1(i*11+10 downto i*11)   <= (others => '0');
                box_y1(i*11+10 downto i*11)   <= (others => '0');
                box_area(i*18+17 downto i*18) <= (others => '0');
              end if;
            end loop;
            n_boxes  <= std_logic_vector(n_valid);
            n_labels <= std_logic_vector(resize(next_l - 1, LW));
            in_frame <= '0';
            done     <= '1';
            st       <= S_PIX;
        end case;
      end if;
    end if;
  end process;

end architecture;
