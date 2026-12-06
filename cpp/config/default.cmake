# The configuration of the project: its default values, the same for every preset.
# cpp/config/local.cmake, not committed, may set any of them again (docs/process/build.md).

# The minimum level of the logs that are compiled: a log below it is not built, neither its call
# nor its text (docs/architecture/components/diag.md). One of TRACE DEBUG INFO WARNING ERROR FATAL
# NONE; NONE compiles no log.
set(QUADRILLE_LOG_MIN_LEVEL DEBUG)
