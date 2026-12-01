-- Videomancer SDK - Open source FPGA-based video effects development kit
-- Copyright (C) 2025 LZX Industries LLC
-- File: echo_trails.vhd - Single-frame transformed echo
-- License: GNU General Public License v3.0
-- https://github.com/lzxindustries/videomancer-sdk
--
-- A non-recursive, 48x32 snapshot delay. Two ping-pong frame buffers ensure
-- that each output echo comes from the previous input frame, never from
-- pixels written earlier in the current frame. The low-resolution echo is
-- nearest-neighbour expanded over the live input.
--
-- Frame storage: two 48x32 YUV frames and two 48x32 key masks (about 26/32
-- iCE40 HX4K block RAMs). This is a one-frame delay, not a long trail.
--
-- Pipeline (8 clocks):
--   1. Register frame addresses and capture the live input
--   2. Synchronous block-RAM read
--   3. Hue products
--   4. Echo mix and key composite
--   5-7. Align output pixels to the four-clock YUV phase convention
--   8. Output registration and matching sync delay
--
-- Controls:
--   Pot 1: Key threshold
--   Pot 2: X position
--   Pot 3: Y position
--   Pot 4: Zoom
--   Pot 5: Rotation
--   Pot 6: Hue shift
--   Switch 7: Freeze
--   Switch 8: Key enable
--   Switch 9: Black/white key
--   Switch 10: Echo boost (up to 110%)
--   Fader 12: Echo mix

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;

architecture echo_trails of program_top is
    constant C_PROCESSING_DELAY_CLKS : integer := 8;
    constant C_EXTRA_DATA_DELAY_CLKS  : integer := 3;
    constant C_GRID_WIDTH            : integer := 48;
    constant C_GRID_HEIGHT           : integer := 32;
    constant C_FRAME_PIXELS           : integer := C_GRID_WIDTH * C_GRID_HEIGHT;

    type t_frame is array (0 to C_FRAME_PIXELS - 1) of std_logic_vector(29 downto 0);
    type t_key_mask is array (0 to C_FRAME_PIXELS - 1) of std_logic;
    type t_sine_table is array (0 to 63) of signed(9 downto 0);

    constant C_SINE : t_sine_table := (
         0 => to_signed(0, 10),    1 => to_signed(50, 10),
         2 => to_signed(100, 10),  3 => to_signed(148, 10),
         4 => to_signed(196, 10),  5 => to_signed(241, 10),
         6 => to_signed(284, 10),  7 => to_signed(324, 10),
         8 => to_signed(361, 10),  9 => to_signed(395, 10),
        10 => to_signed(425, 10), 11 => to_signed(451, 10),
        12 => to_signed(472, 10), 13 => to_signed(489, 10),
        14 => to_signed(501, 10), 15 => to_signed(509, 10),
        16 => to_signed(511, 10), 17 => to_signed(509, 10),
        18 => to_signed(501, 10), 19 => to_signed(489, 10),
        20 => to_signed(472, 10), 21 => to_signed(451, 10),
        22 => to_signed(425, 10), 23 => to_signed(395, 10),
        24 => to_signed(361, 10), 25 => to_signed(324, 10),
        26 => to_signed(284, 10), 27 => to_signed(241, 10),
        28 => to_signed(196, 10), 29 => to_signed(148, 10),
        30 => to_signed(100, 10), 31 => to_signed(50, 10),
        32 => to_signed(0, 10),   33 => to_signed(-50, 10),
        34 => to_signed(-100, 10),35 => to_signed(-148, 10),
        36 => to_signed(-196, 10),37 => to_signed(-241, 10),
        38 => to_signed(-284, 10),39 => to_signed(-324, 10),
        40 => to_signed(-361, 10),41 => to_signed(-395, 10),
        42 => to_signed(-425, 10),43 => to_signed(-451, 10),
        44 => to_signed(-472, 10),45 => to_signed(-489, 10),
        46 => to_signed(-501, 10),47 => to_signed(-509, 10),
        48 => to_signed(-511, 10),49 => to_signed(-509, 10),
        50 => to_signed(-501, 10),51 => to_signed(-489, 10),
        52 => to_signed(-472, 10),53 => to_signed(-451, 10),
        54 => to_signed(-425, 10),55 => to_signed(-395, 10),
        56 => to_signed(-361, 10),57 => to_signed(-324, 10),
        58 => to_signed(-284, 10),59 => to_signed(-241, 10),
        60 => to_signed(-196, 10),61 => to_signed(-148, 10),
        62 => to_signed(-100, 10),63 => to_signed(-50, 10)
    );

    function sine_q9(index : integer) return signed is
    begin
        return C_SINE(index mod 64);
    end function;

    signal frame_a : t_frame := (others => (others => '0'));
    signal frame_b : t_frame := (others => (others => '0'));
    signal mask_a  : t_key_mask := (others => '0');
    signal mask_b  : t_key_mask := (others => '0');
    signal s_front : std_logic := '0';

    signal s_key_enable : std_logic;
    signal s_key_white  : std_logic;
    signal s_freeze     : std_logic;
    signal s_boost      : std_logic;

    signal s_x_cell       : integer range 0 to C_GRID_WIDTH - 1 := 0;
    signal s_x_subpixel  : integer range 0 to 14 := 0;
    signal s_y_cell       : integer range 0 to C_GRID_HEIGHT - 1 := 0;
    signal s_y_subline   : integer range 0 to 17 := 0;
    signal s_prev_avid   : std_logic := '0';
    signal s_prev_vsync_n : std_logic := '1';
    signal s_frame_swap_req : std_logic := '0';

    signal s_read_addr  : integer range 0 to C_FRAME_PIXELS - 1 := 0;
    signal s_read_valid : std_logic := '0';
    signal s_mem_rd_addr  : integer range 0 to C_FRAME_PIXELS - 1 := 0;
    signal s_mem_rd_front : std_logic := '0';
    signal s_mem_rd_valid : std_logic := '0';
    signal s_rd_front     : std_logic := '0';
    signal s_rd_valid     : std_logic := '0';
    signal s_frame_a_pixel : std_logic_vector(29 downto 0) := (others => '0');
    signal s_frame_b_pixel : std_logic_vector(29 downto 0) := (others => '0');
    signal s_mask_a_pixel  : std_logic := '0';
    signal s_mask_b_pixel  : std_logic := '0';

    signal s_mem_wr_addr  : integer range 0 to C_FRAME_PIXELS - 1 := 0;
    signal s_mem_wr_data  : std_logic_vector(29 downto 0) := (others => '0');
    signal s_mem_wr_mask  : std_logic := '0';
    signal s_mem_wr_front : std_logic := '0';
    signal s_mem_wr_valid : std_logic := '0';

    signal s_src_y       : unsigned(9 downto 0) := (others => '0');
    signal s_src_u       : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_src_v       : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_src_valid   : std_logic := '0';
    signal s_src_avid    : std_logic := '0';
    signal s_src_freeze  : std_logic := '0';
    signal s_src_gain    : unsigned(10 downto 0) := (others => '0');
    signal s_src_d_y       : unsigned(9 downto 0) := (others => '0');
    signal s_src_d_u       : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_src_d_v       : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_src_d_valid   : std_logic := '0';
    signal s_src_d_avid    : std_logic := '0';
    signal s_src_d_freeze  : std_logic := '0';
    signal s_src_d_gain    : unsigned(10 downto 0) := (others => '0');

    signal s_h_y         : unsigned(9 downto 0) := (others => '0');
    signal s_h_u_cos     : signed(20 downto 0) := (others => '0');
    signal s_h_v_sin     : signed(20 downto 0) := (others => '0');
    signal s_h_u_sin     : signed(20 downto 0) := (others => '0');
    signal s_h_v_cos     : signed(20 downto 0) := (others => '0');
    signal s_h_mask      : std_logic := '0';
    signal s_h_src_y     : unsigned(9 downto 0) := (others => '0');
    signal s_h_src_u     : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_h_src_v     : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_h_src_valid : std_logic := '0';
    signal s_h_avid      : std_logic := '0';
    signal s_h_freeze    : std_logic := '0';
    signal s_h_gain      : unsigned(10 downto 0) := (others => '0');

    signal s_mix_y : std_logic_vector(9 downto 0) := (others => '0');
    signal s_mix_u : std_logic_vector(9 downto 0) := std_logic_vector(to_unsigned(512, 10));
    signal s_mix_v : std_logic_vector(9 downto 0) := std_logic_vector(to_unsigned(512, 10));

begin
    s_key_enable <= registers_in(6)(1);
    s_key_white  <= registers_in(6)(2);
    s_freeze     <= registers_in(6)(0);
    s_boost      <= registers_in(6)(3);

    -- Map each output pixel to a nearest-neighbour cell in the previous frame.
    p_transform_address : process(all)
        variable v_index      : integer range 0 to 63;
        variable v_dx         : integer range -24 to 23;
        variable v_dy         : integer range -16 to 15;
        variable v_pan_x      : integer range -24 to 24;
        variable v_pan_y      : integer range -16 to 16;
        variable v_zoom_knob  : integer range 0 to 1023;
        variable v_zoom_delta : unsigned(9 downto 0);
        variable v_zoom_reduction : integer range 0 to 256;
        variable v_zoom       : unsigned(10 downto 0);
        variable v_zoom_s     : signed(11 downto 0);
        variable v_rot_x      : signed(17 downto 0);
        variable v_rot_y      : signed(17 downto 0);
        variable v_scaled_x   : integer;
        variable v_scaled_y   : integer;
        variable v_x          : integer;
        variable v_y          : integer;
    begin
        v_index := to_integer(unsigned(registers_in(4)(9 downto 4)));
        v_dx := s_x_cell - 24;
        v_dy := s_y_cell - 16;
        v_pan_x := to_integer(shift_right(
            (signed('0' & registers_in(1)) - to_signed(512, 11)) *
            to_signed(48, 7), 10));
        v_pan_y := to_integer(shift_right(
            (signed('0' & registers_in(2)) - to_signed(512, 11)) *
            to_signed(32, 7), 10));
        v_zoom_knob := to_integer(unsigned(registers_in(3)));
        if v_zoom_knob < 512 then
            v_zoom := to_unsigned(1024 - v_zoom_knob, 11);
        else
            v_zoom_delta := to_unsigned(v_zoom_knob - 512, 10);
            v_zoom_reduction :=
                to_integer(shift_right(v_zoom_delta, 2)) +
                to_integer(shift_right(v_zoom_delta, 4)) +
                to_integer(shift_right(v_zoom_delta, 6)) +
                to_integer(shift_right(v_zoom_delta, 8));
            v_zoom := to_unsigned(512 - v_zoom_reduction, 11);
        end if;
        v_zoom_s := signed('0' & std_logic_vector(v_zoom));

        v_rot_x := resize(to_signed(v_dx, 7) * sine_q9((v_index + 16) mod 64), 18)
                   - resize(to_signed(v_dy, 7) * sine_q9(v_index), 18);
        v_rot_y := resize(to_signed(v_dx, 7) * sine_q9(v_index), 18)
                   + resize(to_signed(v_dy, 7) * sine_q9((v_index + 16) mod 64), 18);
        v_scaled_x := to_integer(shift_right(v_rot_x * v_zoom_s, 18));
        v_scaled_y := to_integer(shift_right(v_rot_y * v_zoom_s, 18));
        v_x := 24 + v_scaled_x + v_pan_x;
        v_y := 16 + v_scaled_y + v_pan_y;

        if s_x_cell >= 0 and s_x_cell < C_GRID_WIDTH
            and s_y_cell >= 0 and s_y_cell < C_GRID_HEIGHT
            and v_x >= 0 and v_x < C_GRID_WIDTH
            and v_y >= 0 and v_y < C_GRID_HEIGHT then
            s_read_addr  <= v_y * C_GRID_WIDTH + v_x;
            s_read_valid <= '1';
        else
            s_read_addr  <= 0;
            s_read_valid <= '0';
        end if;
    end process p_transform_address;

    -- Track active pixels and lines. Interlaced SD fields occupy alternate
    -- halves of the 32-row echo image.
    p_coordinates : process(clk)
    begin
        if rising_edge(clk) then
            s_prev_avid <= data_in.avid;
            s_prev_vsync_n <= data_in.vsync_n;
            s_frame_swap_req <= '0';

            if data_in.vsync_n = '0' and s_prev_vsync_n = '1' then
                if registers_in(8)(3 downto 0) = C_NTSC
                    or registers_in(8)(3 downto 0) = C_PAL then
                    if data_in.field_n = '0' then
                        s_frame_swap_req <= '1';
                    end if;
                    if data_in.field_n = '1' then
                        s_y_cell <= 16;
                    else
                        s_y_cell <= 0;
                    end if;
                else
                    s_frame_swap_req <= '1';
                    s_y_cell <= 0;
                end if;
                s_y_subline <= 0;
            end if;

            if data_in.avid = '1' and s_prev_avid = '0' then
                s_x_cell      <= 0;
                s_x_subpixel  <= 0;
            elsif data_in.avid = '1' then
                if s_x_subpixel = 14 then
                    s_x_subpixel <= 0;
                    if s_x_cell = C_GRID_WIDTH - 1 then
                        s_x_cell <= 0;
                    else
                        s_x_cell <= s_x_cell + 1;
                    end if;
                else
                    s_x_subpixel <= s_x_subpixel + 1;
                end if;
            end if;

            if data_in.avid = '0' and s_prev_avid = '1' then
                if registers_in(8)(3 downto 0) = C_PAL
                    or registers_in(8)(3 downto 0) = C_576P then
                    if s_y_subline = 17 then
                        s_y_subline <= 0;
                        if s_y_cell = C_GRID_HEIGHT - 1 then
                            s_y_cell <= 0;
                        else
                            s_y_cell <= s_y_cell + 1;
                        end if;
                    else
                        s_y_subline <= s_y_subline + 1;
                    end if;
                else
                    if s_y_subline = 14 then
                        s_y_subline <= 0;
                        if s_y_cell = C_GRID_HEIGHT - 1 then
                            s_y_cell <= 0;
                        else
                            s_y_cell <= s_y_cell + 1;
                        end if;
                    else
                        s_y_subline <= s_y_subline + 1;
                    end if;
                end if;
                s_x_cell     <= 0;
                s_x_subpixel <= 0;
            end if;
        end if;
    end process p_coordinates;

    -- Register memory interfaces separately so the frame buffers infer as
    -- synchronous block RAM rather than large flip-flop arrays.
    p_frame_addresses : process(clk)
        variable v_key_valid : boolean;
        variable v_threshold : integer;
        variable v_luma      : integer;
        variable v_addr      : integer range 0 to C_FRAME_PIXELS - 1;
    begin
        if rising_edge(clk) then
            v_addr := s_y_cell * C_GRID_WIDTH + s_x_cell;
            v_threshold := to_integer(unsigned(registers_in(0)(9 downto 2)));
            v_luma := to_integer(unsigned(data_in.y));
            v_key_valid := true;

            if s_key_enable = '1' then
                if s_key_white = '1' then
                    v_key_valid := v_luma < (1023 - v_threshold);
                else
                    v_key_valid := v_luma > v_threshold;
                end if;
            end if;

            s_mem_rd_addr  <= s_read_addr;
            s_mem_rd_front <= s_front;
            s_mem_rd_valid <= data_in.avid and s_read_valid;

            s_mem_wr_addr  <= v_addr;
            s_mem_wr_data  <= data_in.y & data_in.u & data_in.v;
            s_mem_wr_front <= s_front;
            if v_key_valid then
                s_mem_wr_mask <= '1';
            else
                s_mem_wr_mask <= '0';
            end if;
            if data_in.avid = '1' and s_x_subpixel = 7 and s_y_subline = 7
                and s_freeze = '0' then
                s_mem_wr_valid <= '1';
            else
                s_mem_wr_valid <= '0';
            end if;

            if s_frame_swap_req = '1' and s_freeze = '0' then
                s_front <= not s_front;
            end if;
        end if;
    end process p_frame_addresses;

    p_frame_a_read : process(clk)
    begin
        if rising_edge(clk) then
            s_frame_a_pixel <= frame_a(s_mem_rd_addr);
            s_mask_a_pixel  <= mask_a(s_mem_rd_addr);
            s_rd_front      <= s_mem_rd_front;
            s_rd_valid      <= s_mem_rd_valid;
        end if;
    end process p_frame_a_read;

    p_frame_b_read : process(clk)
    begin
        if rising_edge(clk) then
            s_frame_b_pixel <= frame_b(s_mem_rd_addr);
            s_mask_b_pixel  <= mask_b(s_mem_rd_addr);
        end if;
    end process p_frame_b_read;

    p_frame_a_write : process(clk)
    begin
        if rising_edge(clk) then
            if s_mem_wr_valid = '1' and s_mem_wr_front = '1' then
                frame_a(s_mem_wr_addr) <= s_mem_wr_data;
                mask_a(s_mem_wr_addr) <= s_mem_wr_mask;
            end if;
        end if;
    end process p_frame_a_write;

    p_frame_b_write : process(clk)
    begin
        if rising_edge(clk) then
            if s_mem_wr_valid = '1' and s_mem_wr_front = '0' then
                frame_b(s_mem_wr_addr) <= s_mem_wr_data;
                mask_b(s_mem_wr_addr) <= s_mem_wr_mask;
            end if;
        end if;
    end process p_frame_b_write;

    -- Capture the live pixel and gain controls alongside the frame read.
    p_capture : process(clk)
        variable v_mix  : integer;
        variable v_gain : integer;
        variable v_key  : boolean;
        variable v_luma : integer;
        variable v_thr  : integer;
    begin
        if rising_edge(clk) then
            s_src_d_y      <= s_src_y;
            s_src_d_u      <= s_src_u;
            s_src_d_v      <= s_src_v;
            s_src_d_valid  <= s_src_valid;
            s_src_d_avid   <= s_src_avid;
            s_src_d_freeze <= s_src_freeze;
            s_src_d_gain   <= s_src_gain;

            s_src_y      <= unsigned(data_in.y);
            s_src_u      <= unsigned(data_in.u);
            s_src_v      <= unsigned(data_in.v);
            s_src_avid   <= data_in.avid;
            s_src_freeze <= s_freeze;

            v_key := true;
            v_luma := to_integer(unsigned(data_in.y));
            v_thr := to_integer(unsigned(registers_in(0)(9 downto 2)));
            if s_key_enable = '1' then
                if s_key_white = '1' then
                    v_key := v_luma < (1023 - v_thr);
                else
                    v_key := v_luma > v_thr;
                end if;
            end if;
            if v_key then
                s_src_valid <= '1';
            else
                s_src_valid <= '0';
            end if;

            v_mix := to_integer(unsigned(registers_in(7)));
            v_gain := v_mix;
            if s_boost = '1' then
                v_gain := v_mix +
                    to_integer(unsigned(registers_in(7)(9 downto 4))) +
                    to_integer(unsigned(registers_in(7)(9 downto 5))) +
                    to_integer(unsigned(registers_in(7)(9 downto 7)));
            end if;
            if v_gain > 1126 then
                v_gain := 1126;
            end if;
            s_src_gain <= to_unsigned(v_gain, 11);
        end if;
    end process p_capture;

    -- Rotate the delayed chroma around neutral gray.
    p_hue_products : process(clk)
        variable v_u_center : signed(10 downto 0);
        variable v_v_center : signed(10 downto 0);
        variable v_angle    : integer;
        variable v_sin      : signed(9 downto 0);
        variable v_cos      : signed(9 downto 0);
        variable v_pixel    : std_logic_vector(29 downto 0);
        variable v_mask     : std_logic;
    begin
        if rising_edge(clk) then
            if s_rd_front = '0' then
                v_pixel := s_frame_a_pixel;
                v_mask := s_mask_a_pixel;
            else
                v_pixel := s_frame_b_pixel;
                v_mask := s_mask_b_pixel;
            end if;

            v_u_center := signed('0' & v_pixel(19 downto 10))
                          - to_signed(512, 11);
            v_v_center := signed('0' & v_pixel(9 downto 0))
                          - to_signed(512, 11);
            v_angle := to_integer(unsigned(registers_in(5)(9 downto 4)));
            v_sin := sine_q9(v_angle);
            v_cos := sine_q9((v_angle + 16) mod 64);

            s_h_y     <= unsigned(v_pixel(29 downto 20));
            s_h_u_cos <= v_u_center * v_cos;
            s_h_v_sin <= v_v_center * v_sin;
            s_h_u_sin <= v_u_center * v_sin;
            s_h_v_cos <= v_v_center * v_cos;
            s_h_mask  <= v_mask and s_rd_valid;

            s_h_src_y     <= s_src_d_y;
            s_h_src_u     <= s_src_d_u;
            s_h_src_v     <= s_src_d_v;
            s_h_src_valid <= s_src_d_valid;
            s_h_avid      <= s_src_d_avid;
            s_h_freeze    <= s_src_d_freeze;
            s_h_gain      <= s_src_d_gain;
        end if;
    end process p_hue_products;

    -- Composite the single delayed frame over the live source. Keyed
    -- backgrounds contribute neither input nor delayed pixels.
    p_echo_mix : process(clk)
        variable v_echo_y      : integer;
        variable v_source_y    : integer;
        variable v_gain_y      : integer;
        variable v_dry_gain    : integer;
        variable v_luma        : integer;
        variable v_u_rot       : integer;
        variable v_v_rot       : integer;
        variable v_source_u    : integer;
        variable v_source_v    : integer;
        variable v_u_mix       : integer;
        variable v_v_mix       : integer;
        variable v_echo_u_gain : integer;
        variable v_echo_v_gain : integer;
        variable v_input_valid : boolean;
        variable v_echo_valid  : boolean;
    begin
        if rising_edge(clk) then
            if s_h_avid = '0' then
                s_mix_y <= (others => '0');
                s_mix_u <= std_logic_vector(to_unsigned(512, 10));
                s_mix_v <= std_logic_vector(to_unsigned(512, 10));
            else
                v_input_valid := s_h_src_valid = '1' and s_h_freeze = '0';
                v_echo_valid := s_h_mask = '1';

                v_echo_y := to_integer(s_h_y);
                v_source_y := to_integer(s_h_src_y);

                v_u_rot := to_integer(shift_right(s_h_u_cos - s_h_v_sin, 9));
                v_v_rot := to_integer(shift_right(s_h_u_sin + s_h_v_cos, 9));
                v_source_u := to_integer(s_h_src_u) - 512;
                v_source_v := to_integer(s_h_src_v) - 512;

                v_gain_y := 0;
                v_echo_u_gain := 0;
                v_echo_v_gain := 0;
                if s_h_gain > to_unsigned(1023, s_h_gain'length) then
                    v_dry_gain := 0;
                else
                    v_dry_gain := 1023 - to_integer(s_h_gain);
                end if;
                if v_echo_valid then
                    v_gain_y := (v_echo_y * to_integer(s_h_gain)) / 1024;
                    v_echo_u_gain := (v_u_rot * to_integer(s_h_gain)) / 1024;
                    v_echo_v_gain := (v_v_rot * to_integer(s_h_gain)) / 1024;
                end if;

                v_luma := v_gain_y;
                v_u_mix := v_echo_u_gain;
                v_v_mix := v_echo_v_gain;
                if v_input_valid then
                    v_luma := v_luma + (v_source_y * v_dry_gain) / 1024;
                    v_u_mix := v_u_mix + (v_source_u * v_dry_gain) / 1024;
                    v_v_mix := v_v_mix + (v_source_v * v_dry_gain) / 1024;
                end if;

                if v_luma > 1023 then
                    v_luma := 1023;
                elsif v_luma < 0 then
                    v_luma := 0;
                end if;
                if v_u_mix > 511 then
                    v_u_mix := 511;
                elsif v_u_mix < -512 then
                    v_u_mix := -512;
                end if;
                if v_v_mix > 511 then
                    v_v_mix := 511;
                elsif v_v_mix < -512 then
                    v_v_mix := -512;
                end if;

                if not v_input_valid and not v_echo_valid then
                    v_luma := 0;
                    v_u_mix := 0;
                    v_v_mix := 0;
                end if;

                s_mix_y <= std_logic_vector(to_unsigned(v_luma, 10));
                s_mix_u <= std_logic_vector(to_unsigned(v_u_mix + 512, 10));
                s_mix_v <= std_logic_vector(to_unsigned(v_v_mix + 512, 10));
            end if;
        end if;
    end process p_echo_mix;

    -- Register output pixels and align all sync fields to the four-cycle path.
    p_output : process(clk)
        type t_sync_delay is array (0 to C_PROCESSING_DELAY_CLKS - 1) of std_logic;
        type t_data_delay is array (0 to C_EXTRA_DATA_DELAY_CLKS - 1)
            of std_logic_vector(29 downto 0);
        variable v_avid  : t_sync_delay := (others => '0');
        variable v_hsync : t_sync_delay := (others => '1');
        variable v_vsync : t_sync_delay := (others => '1');
        variable v_field : t_sync_delay := (others => '1');
        variable v_data  : t_data_delay := (others => (others => '0'));
    begin
        if rising_edge(clk) then
            v_avid  := data_in.avid    & v_avid(0 to C_PROCESSING_DELAY_CLKS - 2);
            v_hsync := data_in.hsync_n & v_hsync(0 to C_PROCESSING_DELAY_CLKS - 2);
            v_vsync := data_in.vsync_n & v_vsync(0 to C_PROCESSING_DELAY_CLKS - 2);
            v_field := data_in.field_n & v_field(0 to C_PROCESSING_DELAY_CLKS - 2);
            for i in C_EXTRA_DATA_DELAY_CLKS - 1 downto 1 loop
                v_data(i) := v_data(i - 1);
            end loop;
            v_data(0) := s_mix_y & s_mix_u & s_mix_v;

            data_out.y       <= v_data(C_EXTRA_DATA_DELAY_CLKS - 1)(29 downto 20);
            data_out.u       <= v_data(C_EXTRA_DATA_DELAY_CLKS - 1)(19 downto 10);
            data_out.v       <= v_data(C_EXTRA_DATA_DELAY_CLKS - 1)(9 downto 0);
            data_out.avid    <= v_avid(C_PROCESSING_DELAY_CLKS - 1);
            data_out.hsync_n <= v_hsync(C_PROCESSING_DELAY_CLKS - 1);
            data_out.vsync_n <= v_vsync(C_PROCESSING_DELAY_CLKS - 1);
            data_out.field_n <= v_field(C_PROCESSING_DELAY_CLKS - 1);
        end if;
    end process p_output;
end architecture echo_trails;
