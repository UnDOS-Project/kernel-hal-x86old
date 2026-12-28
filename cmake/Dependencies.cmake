include_guard(GLOBAL)
include(FetchContent)
include("${CMAKE_CURRENT_LIST_DIR}/DependenciesLock.cmake")

foreach (dependency IN LISTS UNDOS_DEPENDENCIES)
    if (dependency STREQUAL "ABI")
        set(sibling undos-abi)
        set(entry CMakeLists.txt)
    else ()
        set(sibling kernel)
        set(entry API/CMakeLists.txt)
    endif ()
    set(UNDOS_${dependency}_SOURCE_DIR "${CMAKE_CURRENT_LIST_DIR}/../../${sibling}"
            CACHE PATH "Local ${dependency} checkout; downloaded when absent")
    if (NOT EXISTS "${UNDOS_${dependency}_SOURCE_DIR}/${entry}")
        string(TOLOWER "${dependency}" name)
        FetchContent_Declare(undos_${name}
                URL "https://github.com/${UNDOS_${dependency}_REPOSITORY}/archive/${UNDOS_${dependency}_REVISION}.tar.gz"
                DOWNLOAD_EXTRACT_TIMESTAMP TRUE
                TLS_VERIFY TRUE
                SOURCE_SUBDIR _download_only)
        FetchContent_MakeAvailable(undos_${name})
        set(UNDOS_${dependency}_SOURCE_DIR "${undos_${name}_SOURCE_DIR}")
    endif ()
endforeach ()
