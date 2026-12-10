# The Wi-Fi values of a program: the SSID and the password of the network that its WifiManager
# joins (docs/process/build.md#configuration).

# Makes wifi/wifi_values.hpp in the build directory of <target>, from cpp/config/wifi_values.hpp.in,
# with the values of the variables named <ssid_variable> and <password_variable> as C++ strings,
# and adds its folder to the target, for it only. It takes the names of the variables, not their
# values, so that a ';' in a value is never split as a list. A value is escaped for C: each '\',
# then each '"', gets a '\' before it; any other character goes in as it is. The header is written
# again only when its text changes.
function(quadrille_wifi_values target ssid_variable password_variable)
    # Quoted at each step: a ';' stays in the value.
    set(wifi_ssid_c "${${ssid_variable}}")
    set(wifi_password_c "${${password_variable}}")
    foreach(name IN ITEMS wifi_ssid_c wifi_password_c)
        string(REPLACE "\\" "\\\\" ${name} "${${name}}")
        string(REPLACE "\"" "\\\"" ${name} "${${name}}")
    endforeach()

    get_target_property(binary_dir ${target} BINARY_DIR)
    set(out_dir ${binary_dir}/${target}-wifi-values)
    configure_file(${CMAKE_CURRENT_FUNCTION_LIST_DIR}/../config/wifi_values.hpp.in
        ${out_dir}/wifi/wifi_values.hpp @ONLY)
    target_include_directories(${target} PRIVATE ${out_dir})
endfunction()
