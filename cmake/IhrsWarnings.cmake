# Compiler warning profiles, linked by every first-party target.
#
#   ihrs_warnings         strict; default for all middleware code
#   ihrs_warnings_legacy  relaxed; for imported code being modernized (ihrs::algo)

add_library(ihrs_warnings INTERFACE)
target_compile_options(ihrs_warnings INTERFACE
  -Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor -Wold-style-cast
  -Wcast-align -Woverloaded-virtual -Wconversion -Wsign-conversion
)

add_library(ihrs_warnings_legacy INTERFACE)
target_compile_options(ihrs_warnings_legacy INTERFACE
  -Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor
)
