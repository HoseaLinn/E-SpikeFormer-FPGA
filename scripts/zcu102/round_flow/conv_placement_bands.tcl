# Seed the four Conv groups (744 DSP48E2) for placement.
proc spk_seed_conv_bands {} {
    if {[info exists ::env(SPK_LOCAL_G3_RAM)] && $::env(SPK_LOCAL_G3_RAM)} {
        set rows {}
        foreach c [get_cells -hier -filter {REF_NAME == RAMB18E2}] {
            if {[regexp {g_active_cluster\[3\]\.g_local_row.*u_active_row/} [get_property NAME $c]]} {
                lappend rows $c
            }
        }
        if {[llength $rows] != 54} {error "Expected 54 G3 weight banks, found [llength $rows]"}
        set localram [create_pblock conv_g3_weights]
        resize_pblock $localram -add {RAMB18_X6Y104:RAMB18_X10Y167 RAMB36_X6Y52:RAMB36_X10Y83}
        set_property IS_SOFT false $localram
        add_cells_to_pblock $localram $rows
        puts "G3_WEIGHT_LOCALITY [llength $rows] RAMB18 in X6..10 Y104..167"
    }
    set groups [dict create]
    foreach c [get_cells -hierarchical -filter {REF_NAME == DSP48E2}] {
        set n [get_property NAME $c]
        if {[regexp {g_local_pe_cluster\[([0-3])\]\.u_pe_cluster/} $n -> g]} {
            dict lappend groups $g $c
        }
    }
    if {$::env(SPK_CONV_BANDS)==3} {
        set fp [open [file join [file dirname [info script]] conv_sites_seed.tsv] r]
        set map [dict create]
        while {[gets $fp line] >= 0} {
            lassign [split $line "\t"] key site
            dict set map $key $site
        }
        close $fp
        set count 0
        dict for {g cells} $groups {
            foreach c $cells {
                set site [dict get $map [get_property NAME $c]]
                set_property LOC $site $c
                incr count
            }
        }
        if {$count != 744} {error "Incomplete Conv site map $count"}
        puts "CONV_DSP_ANCHOR count=$count"
        return
    }
    foreach {g extent} {
        0 DSP48E2_X8Y98:DSP48E2_X17Y143
        1 DSP48E2_X0Y130:DSP48E2_X8Y167
        2 DSP48E2_X0Y98:DSP48E2_X8Y143
        3 DSP48E2_X8Y130:DSP48E2_X17Y167
    } {
        if {$::env(SPK_CONV_BANDS) == 2} {
            set extent [lindex {DSP48E2_X9Y110:DSP48E2_X17Y143
                                DSP48E2_X0Y131:DSP48E2_X8Y167
                                DSP48E2_X0Y103:DSP48E2_X8Y141
                                DSP48E2_X9Y137:DSP48E2_X17Y167} $g]
        }
        if {$::env(SPK_CONV_BANDS) == 4} {
            set extent [lindex {DSP48E2_X9Y96:DSP48E2_X17Y131
                                DSP48E2_X0Y132:DSP48E2_X8Y167
                                DSP48E2_X0Y96:DSP48E2_X8Y131
                                DSP48E2_X9Y132:DSP48E2_X17Y167} $g]
        }
        set cells [dict get $groups $g]
        if {[llength $cells]!=186} {error "Conv group $g count mismatch"}
        set block [create_pblock conv_seed_$g]
        resize_pblock $block -add $extent
        set_property IS_SOFT [expr {$::env(SPK_CONV_BANDS) != 4}] $block
        add_cells_to_pblock $block $cells
        puts "CONV_DSP_SEED group=$g count=[llength $cells] band=$extent soft=[get_property IS_SOFT $block]"
    }
}
spk_seed_conv_bands
