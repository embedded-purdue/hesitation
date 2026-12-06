if { $argc < 1 } {
    puts "ERROR: No testbench top module specified."
    exit 1
}

set tb_top [lindex $argv 0]
set wcfg_dir "sim/wav"
set wcfg_file [file normalize "${wcfg_dir}/${tb_top}.wcfg"]

open_project ./project/vivado_sim.xpr

set_property top $tb_top [get_filesets sim_1]
update_compile_order -fileset sim_1

launch_simulation -mode behavioral

# Close the default Untitled wave config Vivado opens at launch
foreach wc [get_wave_configs -quiet] {
    close_wave_config $wc
}

if { [file exists $wcfg_file] } {
    open_wave_config $wcfg_file
    puts "Loaded wave configuration: $wcfg_file"
} else {
    puts "Creating new wave configuration: $wcfg_file"
    file mkdir $wcfg_dir
    
    create_wave_config $tb_top
    restart
    
    # Target the testbench top scope explicitly instead of "/"
    set top_objs [get_objects -quiet "/${tb_top}/*"]
    if { [llength $top_objs] > 0 } {
        add_wave $top_objs
    } else {
        add_wave /
    }
    
    save_wave_config $wcfg_file
    set_property needs_save false [current_wave_config]
}

restart
run -all
