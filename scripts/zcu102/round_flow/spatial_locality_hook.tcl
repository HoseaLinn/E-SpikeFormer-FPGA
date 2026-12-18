if {![info exists output]} { set output [expr {[info exists ::env(SPK_BUILD_DIR)] ? $::env(SPK_BUILD_DIR) : [file dirname [info script]]}] }
if {![info exists repo_root]} {
    if {[info exists ::env(SPK_REPO_ROOT)]} {
        set repo_root [file normalize $::env(SPK_REPO_ROOT)]
    } else {
        set repo_root [file normalize [file join [file dirname [info script]] ../../..]]
    }
}
set source_root $repo_root
set private_lanes 2
source "$repo_root/scripts/zcu102/flow_signoff_250mhz/physical_shared.tcl"
