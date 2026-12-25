find_package(Git QUIET)
set(release_tags "")
if(Git_FOUND)
	execute_process(
		COMMAND ${GIT_EXECUTABLE} tag --merged HEAD --list "v*"
		WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
		OUTPUT_VARIABLE release_tags
		ERROR_QUIET)
	execute_process(
		COMMAND ${GIT_EXECUTABLE} rev-parse --git-dir --git-common-dir
		WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
		OUTPUT_VARIABLE git_dirs
		OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
	# Without these, a build keeps the old version after a fetch or checkout brings in a newer tag.
	if(git_dirs MATCHES "^([^\n]+)\n([^\n]+)$")
		get_filename_component(git_dir "${CMAKE_MATCH_1}" ABSOLUTE BASE_DIR "${PROJECT_SOURCE_DIR}")
		get_filename_component(git_common_dir "${CMAKE_MATCH_2}" ABSOLUTE BASE_DIR "${PROJECT_SOURCE_DIR}")
		file(GLOB watched_tags CONFIGURE_DEPENDS "${git_common_dir}/refs/tags/v*")
		foreach(watched "${git_common_dir}/packed-refs" "${git_dir}/logs/HEAD")
			if(EXISTS "${watched}")
				set_property(
					DIRECTORY
					APPEND
					PROPERTY CMAKE_CONFIGURE_DEPENDS "${watched}")
			endif()
		endforeach()
	endif()
endif()

string(REPLACE "\n" ";" release_tags "${release_tags}")
set(tagged_version "")
foreach(tag IN LISTS release_tags)
	if(tag MATCHES "^v([0-9]+\\.[0-9]+\\.[0-9]+)(-|$)")
		if("${CMAKE_MATCH_1}" VERSION_GREATER "${tagged_version}")
			set(tagged_version "${CMAKE_MATCH_1}")
		endif()
	endif()
endforeach()

if(tagged_version STREQUAL "")
	message(WARNING "No release tag in this history, building as ${PROJECT_VERSION}. "
					"Run 'git fetch --tags' (add --unshallow in a shallow clone) against the release repository.")
elseif(tagged_version VERSION_GREATER PROJECT_VERSION)
	set(PROJECT_VERSION "${tagged_version}")
	string(REPLACE "." ";" version_parts "${tagged_version}")
	list(GET version_parts 0 PROJECT_VERSION_MAJOR)
	list(GET version_parts 1 PROJECT_VERSION_MINOR)
	list(GET version_parts 2 PROJECT_VERSION_PATCH)
	# CPack reads the CMAKE_PROJECT_ copies that project() set.
	foreach(suffix "" _MAJOR _MINOR _PATCH)
		set(CMAKE_PROJECT_VERSION${suffix} "${PROJECT_VERSION${suffix}}")
	endforeach()
endif()
message(STATUS "Building as version ${PROJECT_VERSION}")
