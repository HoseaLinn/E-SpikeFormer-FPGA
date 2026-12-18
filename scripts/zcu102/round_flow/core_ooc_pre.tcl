set_param general.maxThreads [expr {[info exists ::env(SPK_MAX_THREADS)] ? int($::env(SPK_MAX_THREADS)) : 8}]
if {[info exists ::env(SPK_BUILD_DIR)] && [file isfile "$::env(SPK_BUILD_DIR)/core_ooc.xdc"]} {
    read_xdc -mode out_of_context "$::env(SPK_BUILD_DIR)/core_ooc.xdc"
} else {
    read_xdc -mode out_of_context "[file dirname [info script]]/core_ooc.xdc"
}
