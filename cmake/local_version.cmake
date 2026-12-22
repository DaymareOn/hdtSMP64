find_package(Git QUIET)
set(release_tags "")
if(Git_FOUND)
	execute_process(
		COMMAND ${GIT_EXECUTABLE} tag --merged HEAD --list "v*"
		WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
		OUTPUT_VARIABLE release_tags
		ERROR_QUIET)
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
					"Run 'git fetch --tags' against the release repository.")
elseif(tagged_version VERSION_GREATER PROJECT_VERSION)
	set(PROJECT_VERSION "${tagged_version}")
	string(REPLACE "." ";" version_parts "${tagged_version}")
	list(GET version_parts 0 PROJECT_VERSION_MAJOR)
	list(GET version_parts 1 PROJECT_VERSION_MINOR)
	list(GET version_parts 2 PROJECT_VERSION_PATCH)
endif()
message(STATUS "Building as version ${PROJECT_VERSION}")
