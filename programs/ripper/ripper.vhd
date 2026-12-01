-- Videomancer SDK - Open source FPGA-based video effects development kit
-- Copyright (C) 2026 Todd Kleppinger
-- File: ripper.vhd - Ripper Program for Videomancer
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
--   Ripper
--
-- Overview:
--   A controllable HDMI / TMDS corruption emulation in the pixel domain.
--   Inspired by the BPMC HDK-01, Teletect Rambend and Teletect Enhancer:
--   line tears, stalled read clocks (strobes), retained blocks, prism
--   (chroma/ luma address separation), posterized data corruption,
--   continuous chroma rotation, and a soft luma key.
--
--   The engine is a single 512-sample ring store per channel group
--   (Y and packed UV), written with live pixels and re-read at a bent
--   address.  Because the store is one-dimensional and re-read on every
--   line, address bends become vertical bands, held regions persist and
--   repeat, and prism offsets drag chroma away from luma.
--
--   Stability is the master control: every stochastic event (line offset,
--   strobe trigger, held-block density, posterize depth) is scaled by it.
--   At Stability = 0 the stochastic path is fully closed (damage = 0),
--   so the wet path equals the live signal; Color and Key remain manual,
--   deterministic controls.
--
-- Resources:
--   5 EBR  (512x10 Y store, 512x20 UV store, read/write ports)
--   ~5,200 LCs
--   2x lfsr16 (pixel-rate + line-rate)
--   3x interpolator_u (live/bent damage crossfade)
--   3x interpolator_u (dry/wet mix)
--
-- Pipeline (20 clocks total, divisible by 4):
--   1 clk  : input registers + pixel counter
--   1 clk  : address computation (write + bent read) + write data
--   1 clk  : BRAM read latency
--   4 clk  : interpolator_u live/bent damage crossfade
--   1 clk  : data corruption (posterize / U-V swap)
--   1 clk  : chroma rotation basis select
--   1 clk  : chroma rotation fraction + clamp
--   1 clk  : key alpha + aligned key data
--   1 clk  : key composite
--   3 clk  : alignment registers
--   4 clk  : interpolator_u dry/wet mix
--   1 clk  : output register
--   Total: 20 clocks (C_PROCESSING_DELAY_CLKS)
--
-- Parameters:
--   Pot 1  (registers_in(0))  : Stability  -- master stochastic depth
--   Pot 2  (registers_in(1))  : Tear       -- per-line address bend
--   Pot 3  (registers_in(2))  : Strobe     -- read-address stalls
--   Pot 4  (registers_in(3))  : Hold       -- write-inhibited blocks
--   Pot 5  (registers_in(4))  : Color      -- continuous chroma rotation
--   Pot 6  (registers_in(5))  : Key        -- soft luma key threshold
--   Tog 7  (registers_in(6)(0)) : Freeze   -- stop writing the store
--   Tog 8  (registers_in(6)(1)) : Key BG   -- black / white
--   Tog 9  (registers_in(6)(2)) : Prism    -- offset chroma read address
--   Tog 10 (registers_in(6)(3)) : Memory   -- feed live / regenerate feedback
--   Tog 11 (registers_in(6)(4)) : Variation-- posterize / U-V swap family
--   Fader  (registers_in(7))  : Mix        -- dry/wet crossfade
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.all;
use work.core_pkg.all;
use work.video_timing_pkg.all;

architecture ripper of program_top is

    -- Total program_top latency.  Must equal the real data latency and be
    -- divisible by 4 for YUV422 chroma / Sync Out phase alignment.
    constant C_PROCESSING_DELAY_CLKS : integer := 20;
    -- Delay-chain index feeding the mix interpolator (data shown in cycle 15).
    constant C_DRY_TAP               : integer := 14;
    -- Delay-chain index feeding the output register (sampled at edge 20).
    constant C_SYNC_TAP              : integer := 18;

    -- 512-sample ring store (2^9)
    constant C_BUF_DEPTH : integer := 9;
    constant C_BUF_SIZE  : integer := 2 ** C_BUF_DEPTH;

    -- Neutral chroma
    constant C_CHROMA_MID : unsigned(C_VIDEO_DATA_WIDTH - 1 downto 0) :=
        to_unsigned(512, C_VIDEO_DATA_WIDTH);

    -- ========================================================================
    -- Register-mapped parameters
    -- ========================================================================
    signal s_stability   : unsigned(9 downto 0);
    signal s_tear        : unsigned(9 downto 0);
    signal s_strobe      : unsigned(9 downto 0);
    signal s_hold        : unsigned(9 downto 0);
    signal s_color       : unsigned(9 downto 0);
    signal s_key_thresh  : unsigned(9 downto 0);
    signal s_mix_amount  : unsigned(9 downto 0);

    signal s_freeze      : std_logic;
    signal s_key_bg      : std_logic;  -- 0 = black, 1 = white
    signal s_prism       : std_logic;
    signal s_regen       : std_logic;
    signal s_variation   : std_logic;

    -- ========================================================================
    -- Derived (stability-scaled) parameters
    -- ========================================================================
    signal s_tear_eff     : unsigned(9 downto 0);
    signal s_strobe_eff   : unsigned(9 downto 0);
    signal s_hold_eff     : unsigned(9 downto 0);
    signal s_damage       : unsigned(9 downto 0);
    signal s_corrupt_bits : unsigned(2 downto 0);

    -- ========================================================================
    -- Random sources
    -- ========================================================================
    signal s_lfsr_fast   : std_logic_vector(15 downto 0);
    signal s_lfsr_line   : std_logic_vector(15 downto 0);
    signal s_hsync_fall  : std_logic := '0';
    signal s_strobe_fire : std_logic;

    -- ========================================================================
    -- Position counters / edges
    -- ========================================================================
    signal s_pix         : unsigned(C_BUF_DEPTH - 1 downto 0) := (others => '0');
    signal s_prev_avid   : std_logic := '0';
    signal s_prev_hsync_n: std_logic := '1';

    -- ========================================================================
    -- Stage 0: input registers
    -- ========================================================================
    signal s_y0          : std_logic_vector(9 downto 0) := (others => '0');
    signal s_u0          : std_logic_vector(9 downto 0) := (others => '0');
    signal s_v0          : std_logic_vector(9 downto 0) := (others => '0');
    signal s_x0          : unsigned(C_BUF_DEPTH - 1 downto 0) := (others => '0');
    signal s_avid0       : std_logic := '0';

    -- ========================================================================
    -- Ring store
    -- ========================================================================
    type t_y_ram is array (0 to C_BUF_SIZE - 1) of std_logic_vector(9 downto 0);
    type t_uv_ram is array (0 to C_BUF_SIZE - 1) of std_logic_vector(19 downto 0);

    signal bram_y  : t_y_ram := (others => (others => '0'));
    signal bram_uv : t_uv_ram := (others => (9 => '1', 19 => '1', others => '0'));

    signal s_wr_addr    : unsigned(C_BUF_DEPTH - 1 downto 0) := (others => '0');
    signal s_wr_y       : std_logic_vector(9 downto 0) := (others => '0');
    signal s_wr_u       : std_logic_vector(9 downto 0) := (others => '0');
    signal s_wr_v       : std_logic_vector(9 downto 0) := (others => '0');
    signal s_wr_en      : std_logic := '0';

    signal s_rd_addr    : unsigned(C_BUF_DEPTH - 1 downto 0) := (others => '0');
    signal s_uv_rd_addr : unsigned(C_BUF_DEPTH - 1 downto 0) := (others => '0');
    signal s_line_off   : unsigned(C_BUF_DEPTH - 1 downto 0) := (others => '0');
    signal s_prism_off  : unsigned(C_BUF_DEPTH - 1 downto 0) := (others => '0');

    signal s_hold_mask  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_hold_cnt   : unsigned(4 downto 0) := (others => '0');

    signal s_mem_y      : std_logic_vector(9 downto 0) := (others => '0');
    signal s_mem_uv     : std_logic_vector(19 downto 0) := (others => '0');

    -- Live path aligned to the BRAM read (both valid in cycle 3)
    signal s_live_y     : std_logic_vector(9 downto 0) := (others => '0');
    signal s_live_u     : std_logic_vector(9 downto 0) := (others => '0');
    signal s_live_v     : std_logic_vector(9 downto 0) := (others => '0');

    -- ========================================================================
    -- Damage crossfade (live <-> bent store), 4 clocks
    -- ========================================================================
    signal s_dmg_y : unsigned(9 downto 0);
    signal s_dmg_u : unsigned(9 downto 0);
    signal s_dmg_v : unsigned(9 downto 0);

    -- ========================================================================
    -- Data corruption
    -- ========================================================================
    signal s_corr_y : std_logic_vector(9 downto 0) := (others => '0');
    signal s_corr_u : std_logic_vector(9 downto 0) := (others => '0');
    signal s_corr_v : std_logic_vector(9 downto 0) := (others => '0');

    -- ========================================================================
    -- Chroma rotation
    -- ========================================================================
    signal s_bu, s_bv, s_nu, s_nv : signed(11 downto 0) := (others => '0');
    signal s_col_y                : unsigned(9 downto 0) := (others => '0');
    signal s_rot_y, s_rot_u, s_rot_v : unsigned(9 downto 0) := (others => '0');

    -- ========================================================================
    -- Keying
    -- ========================================================================
    signal s_key_y, s_key_u, s_key_v : unsigned(9 downto 0) := (others => '0');
    signal s_alpha                   : unsigned(4 downto 0) := (others => '0');
    signal s_comp_y, s_comp_u, s_comp_v : unsigned(9 downto 0) := (others => '0');

    -- ========================================================================
    -- Alignment registers and mix
    -- ========================================================================
    signal s_al1_y, s_al1_u, s_al1_v : unsigned(9 downto 0) := (others => '0');
    signal s_al2_y, s_al2_u, s_al2_v : unsigned(9 downto 0) := (others => '0');
    signal s_al3_y, s_al3_u, s_al3_v : unsigned(9 downto 0) := (others => '0');

    signal s_dry_y, s_dry_u, s_dry_v : unsigned(9 downto 0) := (others => '0');
    signal s_mix_y, s_mix_u, s_mix_v : unsigned(9 downto 0) := (others => '0');

    -- ========================================================================
    -- Delay chains
    -- ========================================================================
    type t_sync_delay is array (0 to C_PROCESSING_DELAY_CLKS - 1) of std_logic;
    type t_data_delay is array (0 to C_PROCESSING_DELAY_CLKS - 1)
        of std_logic_vector(9 downto 0);

    signal s_dly_hsync : t_sync_delay := (others => '1');
    signal s_dly_vsync : t_sync_delay := (others => '1');
    signal s_dly_field : t_sync_delay := (others => '1');
    signal s_dly_avid  : t_sync_delay := (others => '0');
    signal s_dly_y     : t_data_delay := (others => (others => '0'));
    signal s_dly_u     : t_data_delay := (others => (others => '0'));
    signal s_dly_v     : t_data_delay := (others => (others => '0'));

    ------------------------------------------------------------------------
    -- Clamp a signed 13-bit value to 10-bit unsigned
    ------------------------------------------------------------------------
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
    -- Register Mapping
    -- ========================================================================
    s_stability  <= unsigned(registers_in(0));
    s_tear       <= unsigned(registers_in(1));
    s_strobe     <= unsigned(registers_in(2));
    s_hold       <= unsigned(registers_in(3));
    s_color      <= unsigned(registers_in(4));
    s_key_thresh <= unsigned(registers_in(5));
    s_freeze     <= registers_in(6)(0);
    s_key_bg     <= registers_in(6)(1);
    s_prism      <= registers_in(6)(2);
    s_regen      <= registers_in(6)(3);
    s_variation  <= registers_in(6)(4);
    s_mix_amount <= unsigned(registers_in(7));

    -- ========================================================================
    -- Stability scaling: every stochastic depth is knob x stability / 1024
    -- ========================================================================
    p_derive : process(clk)
    begin
        if rising_edge(clk) then
            s_tear_eff     <= resize(shift_right(s_tear * s_stability, 10), 10);
            s_strobe_eff   <= resize(shift_right(s_strobe * s_stability, 10), 10);
            s_hold_eff     <= resize(shift_right(s_hold * s_stability, 10), 10);
            s_corrupt_bits <= s_stability(9 downto 7);
        end if;
    end process;

    -- Effective damage is the strongest active bend family.
    p_damage : process(s_tear_eff, s_strobe_eff, s_hold_eff)
        variable v : unsigned(9 downto 0);
    begin
        v := s_tear_eff;
        if s_strobe_eff > v then
            v := s_strobe_eff;
        end if;
        if s_hold_eff > v then
            v := s_hold_eff;
        end if;
        s_damage <= v;
    end process;

    -- ========================================================================
    -- Random sources
    -- ========================================================================
    lfsr_fast_inst : entity work.lfsr16
        port map(clk => clk, enable => '1', seed => x"BEEF", load => '0',
                 q => s_lfsr_fast);

    lfsr_line_inst : entity work.lfsr16
        port map(clk => clk,
                 enable => s_hsync_fall and (not s_freeze),
                 seed => x"1234", load => '0',
                 q => s_lfsr_line);

    s_strobe_fire <= '1' when unsigned(s_lfsr_fast(9 downto 0)) < s_strobe_eff
                     else '0';

    -- Prism drag: chroma read trails luma by a fixed amount plus Tear depth.
    s_prism_off <= to_unsigned(16, C_BUF_DEPTH)
                   + resize(shift_right(s_tear_eff, 4), C_BUF_DEPTH);

    -- ========================================================================
    -- Edge detection (HSYNC falling = start of a line)
    -- ========================================================================
    p_edges : process(clk)
    begin
        if rising_edge(clk) then
            s_prev_hsync_n <= data_in.hsync_n;
            s_hsync_fall <= '0';
            if data_in.hsync_n = '0' and s_prev_hsync_n = '1' then
                s_hsync_fall <= '1';
            end if;
        end if;
    end process;

    -- ========================================================================
    -- Hold mask: one bit per 16-pixel block; set density follows Hold depth.
    -- A held block is not written, so its pixels persist and repeat.
    -- ========================================================================
    p_hold_mask : process(clk)
        variable v_bit : std_logic;
    begin
        if rising_edge(clk) then
            if s_hsync_fall = '1' then
                if unsigned(s_lfsr_line(9 downto 0)) < s_hold_eff then
                    v_bit := '1';
                else
                    v_bit := '0';
                end if;
                s_hold_mask <= s_hold_mask(30 downto 0) & v_bit;
            end if;
        end if;
    end process;

    -- ========================================================================
    -- Active-pixel counter (wraps modulo 512)
    -- ========================================================================
    p_pixel_count : process(clk)
    begin
        if rising_edge(clk) then
            if data_in.avid = '1' then
                if s_prev_avid = '0' then
                    s_pix <= (others => '0');
                else
                    s_pix <= s_pix + 1;
                end if;
            else
                s_pix <= (others => '0');
            end if;
            s_prev_avid <= data_in.avid;
        end if;
    end process;

    -- ========================================================================
    -- Stage 0: input registers
    -- ========================================================================
    p_input : process(clk)
    begin
        if rising_edge(clk) then
            s_y0    <= data_in.y;
            s_u0    <= data_in.u;
            s_v0    <= data_in.v;
            s_x0    <= s_pix;
            s_avid0 <= data_in.avid;
        end if;
    end process;

    -- ========================================================================
    -- Stage 1: write address / bent read address / write data
    --   Write:  addr = x (mod 512), inhibited by Freeze or held block
    --   Read:   addr = x +/- line offset, frozen by strobe hold counter
    -- ========================================================================
    p_addr : process(clk)
        variable v_off : signed(19 downto 0);
        variable v_rd  : unsigned(C_BUF_DEPTH - 1 downto 0);
    begin
        if rising_edge(clk) then
            -- Per-line tear offset: centred LFSR value scaled by Tear x Stability
            v_off := (signed('0' & s_lfsr_line(8 downto 0)) - 256)
                     * signed('0' & s_tear_eff(9 downto 1));
            s_line_off <= unsigned(v_off(18 downto 10));

            -- Write side.  In Regen mode the store is rewritten from its own
            -- bent read, so the frame content recirculates and slowly smears
            -- instead of being refreshed by the live feed.
            s_wr_addr <= s_x0;
            if s_regen = '1' then
                -- Regen: leaky recirculation.  Each store cell keeps 7/8 of
                -- its bent-read content and takes 1/8 of the live pixel, so
                -- the frame drifts and blends without collapsing to static.
                s_wr_y <= std_logic_vector(unsigned(s_mem_y)
                          - shift_right(unsigned(s_mem_y), 3)
                          + shift_right(unsigned(s_y0), 3));
                s_wr_u <= std_logic_vector(unsigned(s_mem_uv(19 downto 10))
                          - shift_right(unsigned(s_mem_uv(19 downto 10)), 3)
                          + shift_right(unsigned(s_u0), 3));
                s_wr_v <= std_logic_vector(unsigned(s_mem_uv(9 downto 0))
                          - shift_right(unsigned(s_mem_uv(9 downto 0)), 3)
                          + shift_right(unsigned(s_v0), 3));
            else
                s_wr_y <= s_y0;
                s_wr_u <= s_u0;
                s_wr_v <= s_v0;
            end if;
            s_wr_en   <= s_avid0 and (not s_freeze)
                         and (not s_hold_mask(to_integer(s_x0(8 downto 4))));

            -- Read side
            if s_hold_cnt /= 0 then
                s_hold_cnt <= s_hold_cnt - 1;
                v_rd := s_rd_addr;              -- stall: repeat current sample
            else
                if s_lfsr_line(15) = '1' then
                    v_rd := s_x0 + s_line_off;  -- mirror bend
                else
                    v_rd := s_x0 - s_line_off;  -- positive tear
                end if;
                s_rd_addr <= v_rd;
                if s_strobe_fire = '1' then
                    s_hold_cnt <= resize(shift_right(s_strobe_eff, 6), 5) + 1;
                end if;
            end if;

            if s_prism = '1' then
                s_uv_rd_addr <= v_rd - s_prism_off;
            else
                s_uv_rd_addr <= v_rd;
            end if;
        end if;
    end process;

    -- ========================================================================
    -- Ring store read (1 clock) / write (same edge, simple dual port)
    -- ========================================================================
    p_bram_read : process(clk)
    begin
        if rising_edge(clk) then
            s_mem_y  <= bram_y(to_integer(s_rd_addr));
            s_mem_uv <= bram_uv(to_integer(s_uv_rd_addr));
        end if;
    end process;

    p_bram_write : process(clk)
    begin
        if rising_edge(clk) then
            if s_wr_en = '1' then
                bram_y(to_integer(s_wr_addr))  <= s_wr_y;
                bram_uv(to_integer(s_wr_addr)) <= s_wr_u & s_wr_v;
            end if;
        end if;
    end process;

    -- ========================================================================
    -- Live path delay to align with the BRAM read (both cycle 3)
    -- ========================================================================
    p_live_delay : process(clk)
    begin
        if rising_edge(clk) then
            s_live_y <= s_wr_y;
            s_live_u <= s_wr_u;
            s_live_v <= s_wr_v;
        end if;
    end process;

    -- ========================================================================
    -- Damage crossfade: live (t=0) to bent store (t=max), 4 clocks
    -- ========================================================================
    dmg_y_inst : entity work.interpolator_u
        generic map(G_WIDTH => 10, G_FRAC_BITS => 8,
                    G_OUTPUT_MIN => 0, G_OUTPUT_MAX => 1023)
        port map(clk => clk, enable => '1',
                 a => unsigned(s_live_y), b => unsigned(s_mem_y),
                 t => s_damage(9 downto 2), result => s_dmg_y, valid => open);

    dmg_u_inst : entity work.interpolator_u
        generic map(G_WIDTH => 10, G_FRAC_BITS => 8,
                    G_OUTPUT_MIN => 0, G_OUTPUT_MAX => 1023)
        port map(clk => clk, enable => '1',
                 a => unsigned(s_live_u), b => unsigned(s_mem_uv(19 downto 10)),
                 t => s_damage(9 downto 2), result => s_dmg_u, valid => open);

    dmg_v_inst : entity work.interpolator_u
        generic map(G_WIDTH => 10, G_FRAC_BITS => 8,
                    G_OUTPUT_MIN => 0, G_OUTPUT_MAX => 1023)
        port map(clk => clk, enable => '1',
                 a => unsigned(s_live_v), b => unsigned(s_mem_uv(9 downto 0)),
                 t => s_damage(9 downto 2), result => s_dmg_v, valid => open);

    -- ========================================================================
    -- Data corruption: posterize by Stability MSBs; Variation 2 swaps U/V.
    -- ========================================================================
    p_corrupt : process(clk)
        variable v_mask : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            v_mask := not (shift_left(to_unsigned(1, 10),
                                       to_integer(s_corrupt_bits)) - 1);
            s_corr_y <= std_logic_vector(s_dmg_y and v_mask);
            if s_variation = '0' then
                s_corr_u <= std_logic_vector(s_dmg_u and v_mask);
                s_corr_v <= std_logic_vector(s_dmg_v and v_mask);
            else
                s_corr_u <= std_logic_vector(s_dmg_v and v_mask);
                s_corr_v <= std_logic_vector(s_dmg_u and v_mask);
            end if;
        end if;
    end process;

    -- ========================================================================
    -- Chroma rotation: 4-quadrant basis with 8-step linear crossfade.
    --   (U,V) -> (-V,U) -> (-U,-V) -> (V,-U) -> (U,V)
    -- Angle 0 leaves colour untouched; midpoints dip chroma amplitude,
    -- which reads as a rotating / desaturating colour drag.
    -- ========================================================================
    p_color_a : process(clk)
        variable cu, cv : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            cu := resize(signed('0' & s_corr_u), 12) - to_signed(512, 12);
            cv := resize(signed('0' & s_corr_v), 12) - to_signed(512, 12);

            case s_color(9 downto 8) is
                when "00" =>
                    s_bu <= cu;   s_bv <= cv;
                    s_nu <= -cv;  s_nv <= cu;
                when "01" =>
                    s_bu <= -cv;  s_bv <= cu;
                    s_nu <= -cu;  s_nv <= -cv;
                when "10" =>
                    s_bu <= -cu;  s_bv <= -cv;
                    s_nu <= cv;   s_nv <= -cu;
                when others =>
                    s_bu <= cv;   s_bv <= -cu;
                    s_nu <= cu;   s_nv <= cv;
            end case;

            s_col_y <= unsigned(s_corr_y);
        end if;
    end process;

    p_color_b : process(clk)
        variable v_frac : signed(3 downto 0);
        variable v_du   : signed(11 downto 0);
        variable v_dv   : signed(11 downto 0);
        variable v_pu   : signed(15 downto 0);
        variable v_pv   : signed(15 downto 0);
        variable v_ru   : signed(12 downto 0);
        variable v_rv   : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            v_frac := signed('0' & s_color(7 downto 5));  -- 0..7
            v_du   := s_nu - s_bu;
            v_dv   := s_nv - s_bv;
            v_pu   := v_du * v_frac;
            v_pv   := v_dv * v_frac;
            v_ru   := resize(s_bu, 13) + resize(shift_right(v_pu, 3), 13);
            v_rv   := resize(s_bv, 13) + resize(shift_right(v_pv, 3), 13);

            s_rot_u <= clamp_u10(v_ru + 512);
            s_rot_v <= clamp_u10(v_rv + 512);
            s_rot_y <= s_col_y;
        end if;
    end process;

    -- ========================================================================
    -- Key alpha: 0 below threshold, ramps to 15 above it. Key = 0 disables
    -- the key entirely (alpha = 16 = fully wet).
    -- ========================================================================
    p_alpha : process(clk)
        variable v_diff : unsigned(9 downto 0);
        variable v_a    : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            s_key_y <= s_rot_y;
            s_key_u <= s_rot_u;
            s_key_v <= s_rot_v;

            if s_key_thresh = 0 then
                s_alpha <= to_unsigned(16, 5);
            else
                if s_rot_y <= s_key_thresh then
                    s_alpha <= (others => '0');
                else
                    v_diff := s_rot_y - s_key_thresh;
                    v_a := resize(shift_right(v_diff, 3), 5);
                    if v_a > 16 then
                        v_a := to_unsigned(16, 5);
                    end if;
                    s_alpha <= v_a;
                end if;
            end if;
        end if;
    end process;

    -- ========================================================================
    -- Key composite over flat black or white background
    --   out = wet + (bg - wet) * (16 - alpha) / 16
    -- ========================================================================
    p_composite : process(clk)
        variable v_inv  : unsigned(4 downto 0);
        variable v_bg   : unsigned(9 downto 0);
        variable v_diff : signed(10 downto 0);
        variable v_prod : signed(16 downto 0);
        variable v_out  : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            v_inv := to_unsigned(16, 5) - s_alpha;

            if s_key_bg = '0' then
                v_bg := to_unsigned(64, 10);
            else
                v_bg := to_unsigned(940, 10);
            end if;

            -- Luma
            v_diff := signed('0' & v_bg) - signed('0' & s_key_y);
            v_prod := v_diff * signed('0' & v_inv);
            v_out  := resize(signed('0' & s_key_y), 13)
                      + resize(shift_right(v_prod, 4), 13);
            s_comp_y <= clamp_u10(v_out);

            -- Chroma toward neutral
            v_diff := signed('0' & C_CHROMA_MID) - signed('0' & s_key_u);
            v_prod := v_diff * signed('0' & v_inv);
            v_out  := resize(signed('0' & s_key_u), 13)
                      + resize(shift_right(v_prod, 4), 13);
            s_comp_u <= clamp_u10(v_out);

            v_diff := signed('0' & C_CHROMA_MID) - signed('0' & s_key_v);
            v_prod := v_diff * signed('0' & v_inv);
            v_out  := resize(signed('0' & s_key_v), 13)
                      + resize(shift_right(v_prod, 4), 13);
            s_comp_v <= clamp_u10(v_out);
        end if;
    end process;

    -- ========================================================================
    -- Alignment registers (3 clocks)
    -- ========================================================================
    p_align : process(clk)
    begin
        if rising_edge(clk) then
            s_al1_y <= s_comp_y;
            s_al1_u <= s_comp_u;
            s_al1_v <= s_comp_v;
            s_al2_y <= s_al1_y;
            s_al2_u <= s_al1_u;
            s_al2_v <= s_al1_v;
            s_al3_y <= s_al2_y;
            s_al3_u <= s_al2_u;
            s_al3_v <= s_al2_v;
        end if;
    end process;

    -- ========================================================================
    -- Dry/wet mix (4 clocks)
    -- ========================================================================
    mix_y_inst : entity work.interpolator_u
        generic map(G_WIDTH => 10, G_FRAC_BITS => 8,
                    G_OUTPUT_MIN => 0, G_OUTPUT_MAX => 1023)
        port map(clk => clk, enable => '1',
                 a => s_dry_y, b => s_al3_y,
                 t => s_mix_amount(9 downto 2), result => s_mix_y, valid => open);

    mix_u_inst : entity work.interpolator_u
        generic map(G_WIDTH => 10, G_FRAC_BITS => 8,
                    G_OUTPUT_MIN => 0, G_OUTPUT_MAX => 1023)
        port map(clk => clk, enable => '1',
                 a => s_dry_u, b => s_al3_u,
                 t => s_mix_amount(9 downto 2), result => s_mix_u, valid => open);

    mix_v_inst : entity work.interpolator_u
        generic map(G_WIDTH => 10, G_FRAC_BITS => 8,
                    G_OUTPUT_MIN => 0, G_OUTPUT_MAX => 1023)
        port map(clk => clk, enable => '1',
                 a => s_dry_v, b => s_al3_v,
                 t => s_mix_amount(9 downto 2), result => s_mix_v, valid => open);

    -- Dry taps: combinational reads of the delay chains so the extra output
    -- register is not double-counted in the latency budget.
    s_dry_y <= unsigned(s_dly_y(C_DRY_TAP));
    s_dry_u <= unsigned(s_dly_u(C_DRY_TAP));
    s_dry_v <= unsigned(s_dly_v(C_DRY_TAP));

    -- ========================================================================
    -- Sync and dry delay chains (20 clocks)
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
            s_dly_y(0)     <= data_in.y;
            s_dly_u(0)     <= data_in.u;
            s_dly_v(0)     <= data_in.v;
        end if;
    end process;

    -- ========================================================================
    -- Output register (20th clock)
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
                data_out.u <= std_logic_vector(to_unsigned(512, 10));
                data_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;

            data_out.avid    <= s_dly_avid(C_SYNC_TAP);
            data_out.hsync_n <= s_dly_hsync(C_SYNC_TAP);
            data_out.vsync_n <= s_dly_vsync(C_SYNC_TAP);
            data_out.field_n <= s_dly_field(C_SYNC_TAP);
        end if;
    end process;

end architecture ripper;
