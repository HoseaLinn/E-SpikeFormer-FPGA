# Fail closed on the native Vivado 2025.1 report format. No Vivado commands
# are used here, so release-gate behavior can be tested with ordinary Tcl.
proc spk_read_report {path} {
    set handle [open $path r]
    try { return [read $handle] } finally { close $handle }
}

proc spk_require_bitstream_signoff {timing_path route_path severe_count} {
    set timing [spk_read_report $timing_path]
    set route [spk_read_report $route_path]
    set failures {}
    set columns {}
    set found_header 0
    foreach line [split $timing "\n"] {
        if {[regexp {^\s*WNS\(ns\).*TPWS Total Endpoints\s*$} $line]} {
            set found_header 1
            continue
        }
        if {$found_header && [regexp {^\s*[+-]?[0-9]} $line]} {
            set columns [regexp -all -inline {\S+} $line]
            break
        }
    }
    if {[llength $columns] != 12} {
        lappend failures "missing or malformed 12-column design timing summary"
    } else {
        set numeric 1
        foreach value $columns {
            if {![regexp {^[+-]?[0-9]+(\.[0-9]+)?$} $value]} {
                set numeric 0
            }
        }
        if {!$numeric} {
            lappend failures "non-numeric design timing summary"
        } else {
            foreach {index label} {0 WNS 4 WHS 8 WPWS} {
                if {[lindex $columns $index] < 0} {
                    lappend failures "$label=[lindex $columns $index]"
                }
            }
            foreach {index label} {1 TNS 2 setup_failing_endpoints 5 THS 6 hold_failing_endpoints 9 TPWS 10 pulse_failing_endpoints} {
                if {[lindex $columns $index] != 0} {
                    lappend failures "$label=[lindex $columns $index]"
                }
            }
            foreach {index label} {3 setup_total_endpoints 7 hold_total_endpoints 11 pulse_total_endpoints} {
                if {[lindex $columns $index] <= 0} {
                    lappend failures "$label is not positive"
                }
            }
        }
    }

    # Explicit timing coverage checks: absence of a section never means zero.
    foreach check {no_clock constant_clock pulse_width_clock unconstrained_internal_endpoints no_input_delay no_output_delay multiple_clock generated_clocks loops partial_input_delay partial_output_delay latch_loops} {
        set pattern [format {checking %s \(([0-9]+)\)} $check]
        if {![regexp $pattern $timing match count]} {
            lappend failures "missing check_timing section: $check"
        } elseif {$count != 0} {
            lappend failures "$check=$count"
        }
    }

    set route_counts [dict create]
    foreach {label key} {"routable nets" routable "fully routed nets" routed "nets with routing errors" errors} {
        set pattern [format {# of %s\.+\s*:\s*([0-9]+)\s*:} $label]
        if {![regexp $pattern $route match count]} {
            lappend failures "missing route status: $label"
        } else {
            dict set route_counts $key $count
        }
    }
    if {[dict size $route_counts] == 3} {
        if {[dict get $route_counts routable] <= 0 ||
            [dict get $route_counts routable] != [dict get $route_counts routed] ||
            [dict get $route_counts errors] != 0} {
            lappend failures "route incomplete or erroneous: $route_counts"
        }
    }
    if {![string is integer -strict $severe_count] || $severe_count != 0} {
        lappend failures "severe_drc_count=$severe_count"
    }
    if {[llength $failures] != 0} {
        error "BITSTREAM_SIGNOFF_REJECTED: [join $failures {; }]"
    }
    return "BITSTREAM_SIGNOFF_PASS: setup/hold/pulse/coverage/route/DRC"
}
