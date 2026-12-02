-- Videomancer SDK - Open source FPGA-based video effects development kit
-- Copyright (C) 2026 Todd Kleppinger
-- File: corrupter.vhd - Corrupter Program for Videomancer
-- License: GNU General Public License v3.0
-- https://github.com/newbloom/videomancer-sdk
--
-- This program is free software: you can redistribute it and/or modify
-- it under the terms of the GNU General Public License as published by
-- the Free Software Foundation, either version 3 of the License, or
-- (at your option) any later version.
--
-- This program is distributed in the hope that it will be useful,
-- but WITHOUT ANY WARRANTY; without even the implied warranty of
-- MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
-- GNU General Public License for more details.
--
-- You should have received a copy of the GNU General Public License
-- along with this program. If not, see <https://www.gnu.org/licenses/>.
--
-- Program Name:
--   Corrupter
--
-- Author:
--   Todd Kleppinger
--
-- Overview:
--   A compact block-based digital corruption effect.  The frame is divided
--   into square cells whose size is set by the Block control.  A per-frame
--   seed is hashed with the cell coordinates, and cells below the Amount
--   threshold are corrupted as a group, so the damage has a stable shape
--   within a frame and re-rolls at every vertical sync.
--
--   Corrupted cells either invert the full YUV sample or, with Invert off,
--   apply a fixed bit pattern to luma and invert chroma for a torn digital
--   look.  Global controls then crush the sample to fewer bits, bend U/V
--   with a signed tint offset, optionally solarize luma, swap or mute
--   chroma, and crossfade the result against the untouched input.
--
--   No BRAM is used: the effect is purely pixel-local, which keeps the
--   design small and easy to extend with spatial stages later.
--
-- Pipeline (8 clocks total, divisible by 4):
--   1 clk : input register + block position capture
--   2 clk : per-cell hash / corruption decision
--   3 clk : crush, tint, swap, mono
--   4 clk : interpolator_u stage 0 (input register)
--   5 clk : interpolator_u stage 1 (difference)
--   6 clk : interpolator_u stage 2 (multiply)
--   7 clk : interpolator_u stage 3 (scale, add dry, clamp)
--   8 clk : output register
--   Total: 8 clocks (C_PROCESSING_DELAY_CLKS)
--
-- Parameters:
--   Pot 1  (registers_in(0))    : Amount   -- share of cells corrupted
--   Pot 2  (registers_in(1))    : Crush    -- posterize depth
--   Pot 3  (registers_in(2))    : Block    -- corruption cell size
--   Pot 4  (registers_in(3))    : Tint     -- signed U/V offset
--   Tog 7  (registers_in(6)(0)) : Invert   -- invert corrupted cells
--   Tog 8  (registers_in(6)(1)) : Swap     -- exchange U and V
--   Tog 9  (registers_in(6)(2)) : Mono     -- mute chroma
--   Tog 10 (registers_in(6)(3)) : Solarize -- invert luma above mid-grey
--   Fader  (registers_in(7))    : Mix      -- dry/wet crossfade
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.all;
use work.core_pkg.all;
use work.video_timing_pkg.all;

architecture corrupter of program_top is

    -- Total program_top latency.  Must equal the real data latency and be
    -- divisible by 4 for YUV422 chroma / Sync Out phase alignment.
    constant C_PROCESSING_DELAY_CLKS : integer := 8;
    -- Sync/avid read one stage before the end of the chain: the output
    -- register itself supplies the final stage, so this keeps sync and data
    -- co-timed (the pattern used by the SDK example programs).
    constant C_SYNC_TAP            : integer := C_PROCESSING_DELAY_CLKS - 2;
    -- Zero-based delay-chain tap used as the dry input of the mix.  dly(0)
    -- enters at clock 1, so the pixel seen at stage 3 is at index 2.
    constant C_MIX_DRY_TAP          : integer := 2;
    constant C_MID                  : unsigned(9 downto 0) :=
        to_unsigned(512, 10);

    ----------------------------------------------------------------------------
    -- Register-mapped parameters
    ----------------------------------------------------------------------------
    signal s_amount   : unsigned(9 downto 0);
    signal s_crush    : unsigned(9 downto 0);
    signal s_block    : unsigned(9 downto 0);
    signal s_tint     : unsigned(9 downto 0);
    signal s_mix      : unsigned(9 downto 0);

    signal s_invert   : std_logic;
    signal s_swap     : std_logic;
    signal s_mono     : std_logic;
    signal s_solarize : std_logic;

    ----------------------------------------------------------------------------
    -- Position counters and frame seed
    ----------------------------------------------------------------------------
    signal s_x            : unsigned(10 downto 0) := (others => '0');
    signal s_line         : unsigned(9 downto 0) := (others => '0');
    signal s_prev_hsync_n : std_logic := '1';
    signal s_prev_vsync_n : std_logic := '1';
    signal s_frame_seed   : unsigned(15 downto 0) := (others => '0');
    signal s_lfsr         : std_logic_vector(15 downto 0);

    ----------------------------------------------------------------------------
    -- Stage 1: input registers
    ----------------------------------------------------------------------------
    signal s1_y    : unsigned(9 downto 0) := (others => '0');
    signal s1_u    : unsigned(9 downto 0) := (others => '0');
    signal s1_v    : unsigned(9 downto 0) := (others => '0');
    signal s1_x    : unsigned(10 downto 0) := (others => '0');
    signal s1_line : unsigned(9 downto 0) := (others => '0');
    signal s1_avid : std_logic := '0';

    ----------------------------------------------------------------------------
    -- Stage 2: cell hash and corruption decision
    ----------------------------------------------------------------------------
    signal s2_y : unsigned(9 downto 0) := (others => '0');
    signal s2_u : unsigned(9 downto 0) := (others => '0');
    signal s2_v : unsigned(9 downto 0) := (others => '0');

    ----------------------------------------------------------------------------
    -- Stage 3: crush, tint, swap and mono
    ----------------------------------------------------------------------------
    signal s3_y : unsigned(9 downto 0) := (others => '0');
    signal s3_u : unsigned(9 downto 0) := (others => '0');
    signal s3_v : unsigned(9 downto 0) := (others => '0');

    ----------------------------------------------------------------------------
    -- Stages 4-7: dry/wet mix result
    ----------------------------------------------------------------------------
    signal s_mix_y : unsigned(9 downto 0) := (others => '0');
    signal s_mix_u : unsigned(9 downto 0) := (others => '0');
    signal s_mix_v : unsigned(9 downto 0) := (others => '0');

    ----------------------------------------------------------------------------
    -- Sync and dry delay chains
    ----------------------------------------------------------------------------
    type t_sync_delay is array (0 to C_PROCESSING_DELAY_CLKS - 1) of std_logic;
    type t_data_delay is array (0 to C_PROCESSING_DELAY_CLKS - 1)
        of unsigned(9 downto 0);

    signal s_dly_hsync : t_sync_delay := (others => '1');
    signal s_dly_vsync : t_sync_delay := (others => '1');
    signal s_dly_field : t_sync_delay := (others => '1');
    signal s_dly_avid  : t_sync_delay := (others => '0');

    signal s_dly_y : t_data_delay := (others => (others => '0'));
    signal s_dly_u : t_data_delay := (others => (others => '0'));
    signal s_dly_v : t_data_delay := (others => (others => '0'));

    ----------------------------------------------------------------------------
    -- Clamp a signed 13-bit value to the 10-bit unsigned video range.
    ----------------------------------------------------------------------------
    function clamp_u10(v : signed(12 downto 0)) return unsigned is
    begin
        if v < 0 then
            return to_unsigned(0, 10);
        elsif v > 1023 then
            return to_unsigned(1023, 10);
        else
            return unsigned(v(9 downto 0));
        end if;
    end function;

begin

    -- ========================================================================
    -- Register mapping
    -- ========================================================================
    s_amount <= unsigned(registers_in(0));
    s_crush  <= unsigned(registers_in(1));
    s_block  <= unsigned(registers_in(2));
    s_tint   <= unsigned(registers_in(3));
    s_mix    <= unsigned(registers_in(7));

    s_invert   <= registers_in(6)(0);
    s_swap     <= registers_in(6)(1);
    s_mono     <= registers_in(6)(2);
    s_solarize <= registers_in(6)(3);

    -- ========================================================================
    -- Random source: one 16-bit LFSR, sampled once per frame.
    -- ========================================================================
    lfsr_inst : entity work.lfsr16
        port map(clk => clk, enable => '1', seed => x"C0DE", load => '0',
                 q => s_lfsr);

    p_frame_seed : process(clk)
    begin
        if rising_edge(clk) then
            if data_in.vsync_n = '0' and s_prev_vsync_n = '1' then
                s_frame_seed <= unsigned(s_lfsr);
            end if;
            s_prev_vsync_n <= data_in.vsync_n;
        end if;
    end process;

    -- ========================================================================
    -- Pixel and line position counters
    -- ========================================================================
    p_counters : process(clk)
    begin
        if rising_edge(clk) then
            if data_in.vsync_n = '0' and s_prev_vsync_n = '1' then
                s_line <= (others => '0');
                s_x    <= (others => '0');
            elsif data_in.hsync_n = '0' and s_prev_hsync_n = '1' then
                s_line <= s_line + 1;
                s_x    <= (others => '0');
            elsif data_in.avid = '1' then
                s_x <= s_x + 1;
            end if;

            s_prev_hsync_n <= data_in.hsync_n;
        end if;
    end process;

    -- ========================================================================
    -- Stage 1: input register + block position capture
    -- ========================================================================
    p_input : process(clk)
    begin
        if rising_edge(clk) then
            s1_y    <= unsigned(data_in.y);
            s1_u    <= unsigned(data_in.u);
            s1_v    <= unsigned(data_in.v);
            s1_x    <= s_x;
            s1_line <= s_line;
            s1_avid <= data_in.avid;
        end if;
    end process;

    -- ========================================================================
    -- Stage 2: per-cell corruption decision.
    --
    -- The cell size is 2^(1 + Block[9:7]) pixels, giving 2 to 256 pixel
    -- cells.  A hash of the cell coordinates and the per-frame seed decides
    -- whether a cell is hit; every pixel in the cell therefore shares the
    -- same decision and the damage keeps a stable block shape.
    -- ========================================================================
    p_corrupt_a : process(clk)
        variable v_shift : integer range 1 to 8;
        variable v_bx    : unsigned(9 downto 0);
        variable v_by    : unsigned(9 downto 0);
        variable v_hash  : unsigned(15 downto 0);
        variable v_y     : unsigned(9 downto 0);
        variable v_u     : unsigned(9 downto 0);
        variable v_v     : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            v_y := s1_y;
            v_u := s1_u;
            v_v := s1_v;

            if s1_avid = '1' then
                v_shift := 1 + to_integer(shift_right(s_block, 7));
                v_bx := resize(shift_right(s1_x, v_shift), 10);
                v_by := resize(shift_right(s1_line, v_shift), 10);

                -- Cheap 16-bit hash: constants 33 and 17 become shifts and
                -- adds, then a XOR fold spreads the cell bits.
                v_hash := (resize(v_bx, 16) sll 5) + resize(v_bx, 16)
                          + (resize(v_by, 16) sll 4) + resize(v_by, 16)
                          + s_frame_seed;
                v_hash := v_hash xor shift_right(v_hash, 7);
                v_hash := v_hash xor shift_left(v_hash, 3);

                if unsigned(v_hash(9 downto 0)) < s_amount then
                    if s_invert = '1' then
                        v_y := not v_y;
                        v_u := not v_u;
                        v_v := not v_v;
                    else
                        v_y := v_y xor to_unsigned(341, 10);  -- x"155"
                        v_u := not v_u;
                        v_v := not v_v;
                    end if;
                end if;
            end if;

            s2_y <= v_y;
            s2_u <= v_u;
            s2_v <= v_v;
        end if;
    end process;

    -- ========================================================================
    -- Stage 3: solarize, bit crush, tint, swap and mono
    -- ========================================================================
    p_corrupt_b : process(clk)
        variable v_y    : unsigned(9 downto 0);
        variable v_u    : unsigned(9 downto 0);
        variable v_v    : unsigned(9 downto 0);
        variable v_tmp  : unsigned(9 downto 0);
        variable v_mask : unsigned(9 downto 0);
        variable v_tint : signed(10 downto 0);
        variable v_uy   : signed(12 downto 0);
        variable v_vy   : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            v_y := s2_y;
            v_u := s2_u;
            v_v := s2_v;

            -- Global solarize ----------------------------------------------
            if s_solarize = '1' and v_y(9) = '1' then
                v_y := not v_y;
            end if;

            -- Bit crush: clear 0..7 low bits -------------------------------
            v_mask := shift_left(to_unsigned(1023, 10),
                                 to_integer(shift_right(s_crush, 7)));
            v_y := v_y and v_mask;
            v_u := v_u and v_mask;
            v_v := v_v and v_mask;

            -- Signed tint offset on both chroma lanes ----------------------
            v_tint := signed('0' & s_tint) - to_signed(512, 11);
            v_uy := resize(signed('0' & v_u), 13) + resize(v_tint, 13);
            v_vy := resize(signed('0' & v_v), 13) + resize(v_tint, 13);
            v_u := clamp_u10(v_uy);
            v_v := clamp_u10(v_vy);

            -- U/V swap and mono -------------------------------------------
            if s_swap = '1' then
                v_tmp := v_u;
                v_u   := v_v;
                v_v   := v_tmp;
            end if;

            if s_mono = '1' then
                v_u := C_MID;
                v_v := C_MID;
            end if;

            s3_y <= v_y;
            s3_u <= v_u;
            s3_v <= v_v;
        end if;
    end process;

    -- ========================================================================
    -- Stages 4-7: dry/wet crossfade using the SDK interpolator.
    -- The interpolator is 4 clocks deep, so its output lands at stage 7 and
    -- the output register at stage 8 completes the 8-clock pipeline.
    -- ========================================================================
    mix_y_inst : entity work.interpolator_u
        generic map(G_WIDTH => 10, G_FRAC_BITS => 10,
                    G_OUTPUT_MIN => 0, G_OUTPUT_MAX => 1023)
        port map(clk => clk, enable => '1',
                 a => s_dly_y(C_MIX_DRY_TAP), b => s3_y,
                 t => s_mix, result => s_mix_y, valid => open);

    mix_u_inst : entity work.interpolator_u
        generic map(G_WIDTH => 10, G_FRAC_BITS => 10,
                    G_OUTPUT_MIN => 0, G_OUTPUT_MAX => 1023)
        port map(clk => clk, enable => '1',
                 a => s_dly_u(C_MIX_DRY_TAP), b => s3_u,
                 t => s_mix, result => s_mix_u, valid => open);

    mix_v_inst : entity work.interpolator_u
        generic map(G_WIDTH => 10, G_FRAC_BITS => 10,
                    G_OUTPUT_MIN => 0, G_OUTPUT_MAX => 1023)
        port map(clk => clk, enable => '1',
                 a => s_dly_v(C_MIX_DRY_TAP), b => s3_v,
                 t => s_mix, result => s_mix_v, valid => open);

    -- ========================================================================
    -- Sync and dry delay chains (8 clocks)
    -- ========================================================================
    p_delay : process(clk)
    begin
        if rising_edge(clk) then
            for i in C_PROCESSING_DELAY_CLKS - 1 downto 1 loop
                s_dly_hsync(i) <= s_dly_hsync(i - 1);
                s_dly_vsync(i) <= s_dly_vsync(i - 1);
                s_dly_field(i) <= s_dly_field(i - 1);
                s_dly_avid(i)  <= s_dly_avid(i - 1);
                s_dly_y(i)     <= s_dly_y(i - 1);
                s_dly_u(i)     <= s_dly_u(i - 1);
                s_dly_v(i)     <= s_dly_v(i - 1);
            end loop;

            s_dly_hsync(0) <= data_in.hsync_n;
            s_dly_vsync(0) <= data_in.vsync_n;
            s_dly_field(0) <= data_in.field_n;
            s_dly_avid(0)  <= data_in.avid;
            s_dly_y(0)     <= unsigned(data_in.y);
            s_dly_u(0)     <= unsigned(data_in.u);
            s_dly_v(0)     <= unsigned(data_in.v);
        end if;
    end process;

    -- ========================================================================
    -- Stage 8: output register
    -- ========================================================================
    p_output : process(clk)
    begin
        if rising_edge(clk) then
            if s_dly_avid(C_SYNC_TAP) = '1' then
                data_out.y <= std_logic_vector(s_mix_y);
                data_out.u <= std_logic_vector(s_mix_u);
                data_out.v <= std_logic_vector(s_mix_v);
            else
                data_out.y <= std_logic_vector(to_unsigned(64, 10));
                data_out.u <= std_logic_vector(C_MID);
                data_out.v <= std_logic_vector(C_MID);
            end if;

            data_out.avid    <= s_dly_avid(C_SYNC_TAP);
            data_out.hsync_n <= s_dly_hsync(C_SYNC_TAP);
            data_out.vsync_n <= s_dly_vsync(C_SYNC_TAP);
            data_out.field_n <= s_dly_field(C_SYNC_TAP);
        end if;
    end process;

end architecture corrupter;
