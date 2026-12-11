# =============================================================================
# Native Gowin EDA Build Script (run with: gw_sh scripts/build_gowin.tcl)
# Target: Sipeed Tang Primer 20K Dock (GW2A-LV18PG256C8/I7, GW2A-18C)
# =============================================================================
set_device -name GW2A-18C GW2A-LV18PG256C8/I7

add_file -type verilog rtl/top/fpv_channel_lut.v
add_file -type verilog rtl/usb/usb_ulpi_host_hackrf.v
add_file -type verilog rtl/usb/async_iq_fifo.v
add_file -type verilog rtl/agc/fpga_rf_agc.v
add_file -type verilog rtl/agc/video_sync_agc.v
add_file -type verilog rtl/dsp/cordic_atan2.v
add_file -type verilog rtl/dsp/fm_video_demod.v
add_file -type verilog rtl/video/sync_separator.v
add_file -type verilog rtl/video/bsram_linedoubler.v
add_file -type verilog rtl/video/osd_overlay.v
add_file -type verilog rtl/video/tmds_encoder.v
add_file -type verilog rtl/video/hdmi_tx_top.v
add_file -type verilog rtl/top/tang20k_fpv_vrx_top.v

add_file -type cst constraints/tang_primer_20k_dock_gowin.cst
add_file -type sdc constraints/tang_primer_20k_dock.sdc

set_option -top_module tang20k_fpv_vrx_top
set_option -verilog_std sysv2017
set_option -use_sspi_as_gpio 1
set_option -use_mspi_as_gpio 1
set_option -use_ready_as_gpio 1
set_option -use_done_as_gpio 1
set_option -output_base_name tang20k_fpv_vrx

run all
