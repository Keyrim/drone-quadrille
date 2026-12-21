# The laptop: act_os runs on the threads of the standard library.
set(ACT_OS_PORT act_os_std)

# The laptop: a program is a plain Linux executable, nothing to add to boot it.

# Makes a program of the laptop: the executable <target>.
function(quadrille_linux_executable target)
    add_executable(${target} ${ARGN})
    target_link_libraries(${target} PRIVATE quadrille-warnings)
endfunction()
