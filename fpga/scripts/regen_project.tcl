set projectName "vivado_sim"
set projectDir "./project"
set targetPart "xc7s50csga324-1"

if {[file exists $projectDir]} {
    file delete -force $projectDir
}

create_project $projectName $projectDir -part $targetPart

set_property target_language Verilog [current_project]
set_property simulator_language Mixed [current_project]

# Add RTL source files
if {[file exists "./src/hdl"]} {
    set hdlFiles [glob -nocomplain "./src/hdl/*.sv"]
    if {[llength $hdlFiles] > 0} {
        add_files -fileset sources_1 -norecurse $hdlFiles
    }
}

# Add constraints
if {[file exists "./src/constraints"]} {
    set xdcFiles [glob -nocomplain "./src/constraints/*.xdc"]
    if {[llength $xdcFiles] > 0} {
        add_files -fileset constrs_1 -norecurse $xdcFiles
    }
}

# Add testbench files recursively and register subfolders as include_dirs
if {[file exists "./sim/testbench"]} {
    # 1. Any top-level .sv files directly in sim/testbench/
    set tbFiles [glob -nocomplain "./sim/testbench/*.sv"]

    # 2. Any .sv files inside subdirectories (e.g., sim/testbench/spi_master/)
    set tbSubDirs [glob -nocomplain -type d "./sim/testbench/*"]
    set incDirs [list]

    foreach dir $tbSubDirs {
        set subFiles [glob -nocomplain "${dir}/*.sv"]
        if {[llength $subFiles] > 0} {
            lappend incDirs [file normalize $dir]
            set tbFiles [concat $tbFiles $subFiles]
        }
    }

    if {[llength $tbFiles] > 0} {
        add_files -fileset sim_1 -norecurse $tbFiles
    }
    if {[llength $incDirs] > 0} {
        set_property include_dirs $incDirs [get_filesets sim_1]
    }
}

if {[file exists "./src/ip"]} {
    set ipFiles [glob -nocomplain "./src/ip/*/*.xci"]
    if {[llength $ipFiles] > 0} {
        import_files -fileset sources_1 $ipFiles
        
        upgrade_ip [get_ips *] -quiet
        generate_target all [get_ips *]
    }
}

if {[file exists "./src/bd/system_bd.tcl"]} {
    source "./src/bd/system_bd.tcl"
    
    update_compile_order -fileset sources_1
}

update_compile_order -fileset sources_1
update_compile_order -fileset sim_1

puts "========================================================"
puts " Project $projectName regenerated successfully!"
puts "========================================================"
