# =============================================================================
# Tang Primer 20K Dock Timing Constraints (Gowin EDA SDC / SUG940)
# Domains:
#   - clk_27m      : 27.000 MHz crystal oscillator (37.037 ns)
#   - tmds_ser_clk : 135.000 MHz rPLL 5x DDR TMDS serial clock (7.407 ns)
#   - pix_clk      : 27.000 MHz CLKDIV(/5) HDMI pixel clock (37.037 ns)
#   - ulpi_clk     : 60.000 MHz USB3317 ULPI PHY clock (16.667 ns)
# =============================================================================

create_clock -name clk_27m  -period 37.037 -waveform {0 18.518} [get_ports {clk_27m}]
create_clock -name ulpi_clk -period 16.667 -waveform {0 8.333}  [get_ports {ulpi_clk}]

set_clock_latency -source 0.4 [get_clocks {ulpi_clk}]

create_generated_clock -name tmds_ser_clk -source [get_ports {clk_27m}] -multiply_by 5 [get_pins {u_tmds_pll/CLKOUT}]
create_generated_clock -name pix_clk      -source [get_pins {u_tmds_pll/CLKOUT}] -divide_by 5 [get_pins {u_pix_clkdiv/CLKOUT}]

# Asynchronous clock groups: 60 MHz ULPI/DSP domain vs 27/135 MHz HDMI domain
set_clock_groups -asynchronous \
    -group [get_clocks {ulpi_clk}] \
    -group [get_clocks {clk_27m tmds_ser_clk pix_clk}]
