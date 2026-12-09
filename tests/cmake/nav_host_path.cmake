# nav_host_path(<NAME> <TYPE> <ORIN_DEFAULT> <DOC> [ENV_NAME...]): a host path for the offline test builds.
# -D<NAME>, else the first non-empty of the environment variables (default: <NAME>), else the Orin path P4A/P4B were
# accepted with. The first configure of a build directory caches the value and a later one keeps it, warning when the
# environment now names another value. Each name is handled once per configure (tests/execution_v2 includes
# tests/source_provenance).
function(nav_host_path name type orin doc)
  get_property(done GLOBAL PROPERTY NAV_HOST_PATH_${name})
  if(done)
    return()
  endif()
  set_property(GLOBAL PROPERTY NAV_HOST_PATH_${name} TRUE)
  set(env_names ${ARGN})
  if(NOT env_names)
    set(env_names ${name})
  endif()
  set(from_env "")
  foreach(env_name IN LISTS env_names)
    if("${from_env}" STREQUAL "" AND NOT "$ENV{${env_name}}" STREQUAL "")
      set(from_env "$ENV{${env_name}}")
      set(from_name "${env_name}")
    endif()
  endforeach()
  if(DEFINED CACHE{${name}})
    if(NOT "${from_env}" STREQUAL "" AND NOT "${from_env}" STREQUAL "$CACHE{${name}}")
      message(WARNING "${from_name}=${from_env} in the environment differs from this build directory's ${name} "
                      "$CACHE{${name}}, which it keeps: pass -D${name}=<value> or remove its CMakeCache.txt")
    endif()
  elseif(NOT "${from_env}" STREQUAL "")
    set(${name} "${from_env}" CACHE ${type} "${doc}")
  else()
    set(${name} "${orin}" CACHE ${type} "${doc}")
  endif()
endfunction()
