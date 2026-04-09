add_rules("mode.debug", "mode.release")

set_warnings("all", "extra")
add_cxxflags("-Wpedantic")
set_languages("c++17")

target("risc")
    set_kind("binary")
    add_files("src/**.cpp")
    add_includedirs("src")


