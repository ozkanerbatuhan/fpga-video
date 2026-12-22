-- Helper functions shared by the video pipeline. Only ieee packages are used.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

package video_pkg is

  -- number of address bits needed for n entries (clog2(640) = 10)
  function clog2(n : positive) return natural;

  -- true -> '1', false -> '0'
  function to_sl(b : boolean) return std_logic;

end package;

package body video_pkg is

  function clog2(n : positive) return natural is
    variable bits  : natural := 0;
    variable reach : positive := 1;   -- 2**bits
  begin
    while reach < n loop
      reach := reach * 2;
      bits  := bits + 1;
    end loop;
    return bits;
  end function;

  function to_sl(b : boolean) return std_logic is
  begin
    if b then
      return '1';
    else
      return '0';
    end if;
  end function;

end package body;
