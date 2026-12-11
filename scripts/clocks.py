# nextpnr-himbaechel per-domain timing constraints matching tang_primer_20k_dock.sdc
#   - ULPI / DSP / AGC domain : 60.0 MHz
#   - HDMI pixel clock domain : 27.0 MHz
#   - HDMI 5x DDR TMDS clock  : 135.0 MHz
for net_name, net in ctx.nets:
    n = str(net_name)
    if n in ("pix_clk", "clk_27m", "clk_27m_IBUF_I_O") or "ref_clk" in n:
        ctx.addClock(n, 27.0)
    elif n in ("tmds_ser_clk",):
        ctx.addClock(n, 135.0)
    elif "ulpi_clk" in n or n == "u_fm_demod.clk":
        ctx.addClock(n, 60.0)
