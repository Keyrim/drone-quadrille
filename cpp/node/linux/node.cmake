# The laptop: a program is a plain Linux executable, nothing to add to boot it.

# Makes a program of the laptop: the executable <target>.
function(quadrille_linux_executable target)
    add_executable(${target} ${ARGN})
    target_link_libraries(${target} PRIVATE quadrille-warnings)
endfunction()
