# Compiler warning profiles, linked by every first-party target.
#
#   ihrs_warnings         strict; default for all middleware code
#   ihrs_warnings_legacy  relaxed; for imported code being modernized (ihrs::algo)
#
# The strict profile reaches every target that links a middleware library, as a usage
# requirement. A target in the relaxed profile sets IHRS_RELAXED_WARNINGS to ON, so that
# linking one (ihrs::algo uses the log of ihrs::core) does not make its own code strict.

add_library(ihrs_warnings INTERFACE)
target_compile_options(ihrs_warnings INTERFACE
  -Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor
  $<$<NOT:$<BOOL:$<TARGET_PROPERTY:IHRS_RELAXED_WARNINGS>>>:-Wold-style-cast;-Wcast-align;-Woverloaded-virtual;-Wconversion;-Wsign-conversion>
)

add_library(ihrs_warnings_legacy INTERFACE)
target_compile_options(ihrs_warnings_legacy INTERFACE
  -Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor
)
