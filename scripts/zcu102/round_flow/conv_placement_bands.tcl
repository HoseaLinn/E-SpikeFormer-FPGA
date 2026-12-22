# Optional placement seeding for the four Conv DSP clusters and local BRAM banks.
# Mode 3 anchors DSP sites from the seed map; no routes are fixed.
proc spk_seed_conv_bands {} {
    if {[info exists ::env(SPK_ANCHOR_MMCM)]} {
        set mm [get_cells -hierarchical -filter {REF_NAME == MMCME4_ADV}]
        if {[llength $mm] != 1} {error "Expected one MMCM"}
        set_property LOC MMCM_X0Y0 $mm
        puts "SPK_MMCM_ANCHOR MMCM_X0Y0 for $mm"
    }
    set seed [expr {[info exists ::env(SPK_SEED_ALT)] ? "seed_b" : "seed_a"}]
    if {[info exists ::env(SPK_TF_ANCHOR)]} {
        set fp [open [file join [file dirname [info script]] tf_sites_${seed}.tsv] r]
        set map [dict create]
        while {[gets $fp line] >= 0} {
            lassign [split $line "\t"] key site
            dict set map $key $site
        }
        close $fp
        set count 0
        foreach c [get_cells -hierarchical -filter {REF_NAME == DSP48E2}] {
            set n [get_property NAME $c]
            if {![dict exists $map $n]} {continue}
            set_property LOC [dict get $map $n] $c
            incr count
        }
        if {$count != 480} {error "Incomplete TF site map $count"}
        puts "SPK_TF_ANCHOR count=$count"
    }
    # Keep the 54 Cluster-3 weight RAMB18 banks close to their consumer DSPs.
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
    # Keep the 26 right-tile RAMs out of the saturated upper-left BRAM window.
    if {[info exists ::env(SPK_LOCAL_RIGHT_CACHE)] && $::env(SPK_LOCAL_RIGHT_CACHE)} {
        set rows [get_cells -hier -filter {(REF_NAME == RAMB36E2 || REF_NAME == RAMB18E2) && NAME =~ */u_activation_provider/u_right_cache/*}]
        if {[llength $rows] != 26} {error "Expected 26 right cache RAMs, found [llength $rows]"}
        set cacheblock [create_pblock conv_tile_cache]
        resize_pblock $cacheblock -add {RAMB36_X0Y36:RAMB36_X6Y63 RAMB18_X0Y72:RAMB18_X6Y127}
        set_property IS_SOFT false $cacheblock
        add_cells_to_pblock $cacheblock $rows
        puts "CONV_TILE_CACHE [llength $rows] BRAM X0..6 Y36..63"
    }
    set groups [dict create]
    foreach c [get_cells -hierarchical -filter {REF_NAME == DSP48E2}] {
        set n [get_property NAME $c]
        if {[regexp {g_local_pe_cluster\[([0-3])\]\.u_pe_cluster/} $n -> g]} {
            dict lappend groups $g $c
        }
    }
    if {$::env(SPK_CONV_BANDS)==3} {
        set fp [open [file join [file dirname [info script]] conv_sites_${seed}.tsv] r]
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
        puts "SPK_CONV_ANCHOR count=$count"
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
        puts "SPK_CONV_SEED group=$g count=[llength $cells] band=$extent soft=[get_property IS_SOFT $block]"
    }
}
spk_seed_conv_bands
