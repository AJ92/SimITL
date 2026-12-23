# Automatically extracts Betaflight source lists from upstream Make files so
# bumping extern/betaflight does not require hand-editing a 100+ file list.
#
# Usage:
#   bf_collect_sources(<bf_root> <out_var> [EXCLUDES <rel_path>...])

function(_bf_parse_mk_var mk_file var_name out_var)
    file(STRINGS "${mk_file}" _lines)
    set(_result "")
    set(_in_var FALSE)
    set(_skip_depth 0)

    foreach(_line IN LISTS _lines)
        # Strip inline comments
        string(REGEX REPLACE "#.*$" "" _clean "${_line}")
        string(STRIP "${_clean}" _trimmed)

        # Track conditional blocks like `ifneq ($(SIMULATOR_BUILD),yes)` so we
        # only collect the simulator-relevant top-level assignments.
        if(_trimmed MATCHES "^ifneq[ \t]+\\(\\$\\(SIMULATOR_BUILD\\),[ \t]*yes\\)")
            math(EXPR _skip_depth "${_skip_depth} + 1")
            continue()
        elseif(_skip_depth GREATER 0)
            if(_trimmed MATCHES "^(if|ifeq|ifneq|ifdef|ifndef)[ \t]")
                math(EXPR _skip_depth "${_skip_depth} + 1")
            elseif(_trimmed MATCHES "^endif")
                math(EXPR _skip_depth "${_skip_depth} - 1")
            endif()
            continue()
        endif()

        if(NOT _in_var)
            if(_trimmed MATCHES "^${var_name}[ \t]*[:+]?=(.*)$")
                set(_rhs "${CMAKE_MATCH_1}")
                if(_rhs MATCHES "\\\\$")
                    set(_in_var TRUE)
                    string(REGEX REPLACE "\\\\$" "" _rhs "${_rhs}")
                endif()
                string(STRIP "${_rhs}" _rhs)
                if(NOT _rhs STREQUAL "")
                    separate_arguments(_tokens UNIX_COMMAND "${_rhs}")
                    list(APPEND _result ${_tokens})
                endif()
            endif()
        else()
            if(_trimmed MATCHES "\\\\$")
                string(REGEX REPLACE "\\\\$" "" _rhs "${_trimmed}")
            else()
                set(_rhs "${_trimmed}")
                set(_in_var FALSE)
            endif()
            string(STRIP "${_rhs}" _rhs)
            if(NOT _rhs STREQUAL "")
                separate_arguments(_tokens UNIX_COMMAND "${_rhs}")
                list(APPEND _result ${_tokens})
            endif()
        endif()
    endforeach()

    # Keep only literal .c paths (ignore $(VAR) expansions)
    set(_filtered "")
    foreach(_item IN LISTS _result)
        if(_item MATCHES "\\.c$" AND NOT _item MATCHES "\\$\\(")
            list(APPEND _filtered "${_item}")
        endif()
    endforeach()

    set(${out_var} "${_filtered}" PARENT_SCOPE)
endfunction()

function(bf_collect_sources bf_root out_var)
    cmake_parse_arguments(ARG "" "PG_OUT_VAR" "EXCLUDES" ${ARGN})

    set(_source_mk "${bf_root}/mk/source.mk")
    set(_sitl_mk   "${bf_root}/src/platform/SIMULATOR/mk/SITL.mk")
    set(_target_mk "${bf_root}/src/platform/SIMULATOR/target/SITL/target.mk")

    # Re-run CMake configure automatically whenever upstream Make lists change
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${_source_mk}"
        "${_sitl_mk}"
        "${_target_mk}"
    )

    _bf_parse_mk_var("${_source_mk}" "PG_SRC"       _pg_src)
    _bf_parse_mk_var("${_source_mk}" "COMMON_SRC"   _common_src)
    _bf_parse_mk_var("${_target_mk}" "TARGET_SRC"   _target_src)
    _bf_parse_mk_var("${_sitl_mk}"   "MCU_EXCLUDES" _mcu_excludes)

    set(_all_rel ${_pg_src} ${_common_src} ${_target_src})
    list(REMOVE_DUPLICATES _all_rel)

    set(_excludes ${_mcu_excludes} ${ARG_EXCLUDES})
    if(_excludes)
        list(REMOVE_ITEM _all_rel ${_excludes})
    endif()

    set(_resolved "")
    foreach(_rel IN LISTS _all_rel)
        set(_cand "${bf_root}/src/main/${_rel}")
        if(EXISTS "${_cand}")
            list(APPEND _resolved "${_cand}")
        else()
            message(WARNING "BetaflightSources: skipping missing source '${_rel}'")
        endif()
    endforeach()

    # Open Location Code library referenced by mk/source.mk
    set(_olc "${bf_root}/lib/main/google/olc/olc.c")
    if(EXISTS "${_olc}")
        list(APPEND _resolved "${_olc}")
    endif()

    # Optionally separate all sources defining PG_REGISTER* (across pg/ and any
    # other module) so they can be linked as direct objects without archive
    # dead-stripping on any platform.
    if(ARG_PG_OUT_VAR)
        set(_pg_resolved "")
        set(_non_pg_resolved "")
        foreach(_src IN LISTS _resolved)
            file(STRINGS "${_src}" _pg_hits REGEX "PG_REGISTER" LIMIT_COUNT 1)
            if(_pg_hits)
                list(APPEND _pg_resolved "${_src}")
            else()
                list(APPEND _non_pg_resolved "${_src}")
            endif()
        endforeach()
        set(${ARG_PG_OUT_VAR} "${_pg_resolved}" PARENT_SCOPE)
        set(${out_var} "${_non_pg_resolved}" PARENT_SCOPE)
    else()
        set(${out_var} "${_resolved}" PARENT_SCOPE)
    endif()
endfunction()
