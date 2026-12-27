# Another clock-locked closing pass from the best routed checkpoint so far; writes the bitstream if it closes.
set ::env(SPK_REPO_ROOT) [file normalize [file join [file dirname [info script]] ../../..]]
set ::env(SPK_TF_BRAM_ROWS) 1
source [file join [file dirname [info script]] fast_postroute_close.tcl]
