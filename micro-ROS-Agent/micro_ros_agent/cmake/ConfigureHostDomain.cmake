# Apply to the pinned Micro-XRCE-DDS Agent v2.4.2 during the superbuild.
set(file "${SOURCE_DIR}/src/cpp/middleware/fastdds/FastDDSMiddleware.cpp")
file(READ "${file}" source)
if(source MATCHES "chuyun_host_domain")
    return()
endif()
set(helper [=[
static int16_t chuyun_host_domain(int16_t requested)
{
    const char* enabled = std::getenv("CHUYUN_MICRO_ROS_USE_HOST_DOMAIN");
    const char* value = std::getenv("ROS_DOMAIN_ID");
    if (!enabled || std::strcmp(enabled, "1") != 0 || !value || !*value)
        return requested;
    char* end = nullptr;
    const long id = std::strtol(value, &end, 10);
    return (*end == '\0' && id >= 0 && id <= 232) ? static_cast<int16_t>(id) : requested;
}
]=])
string(REPLACE "namespace eprosima {" "#include <cstdlib>\n#include <cstring>\n\nnamespace eprosima {" source "${source}")
string(REPLACE "using namespace fastrtps::xmlparser;" "using namespace fastrtps::xmlparser;\n\n${helper}" source "${source}")
string(REGEX MATCHALL "new FastDDSParticipant\\((participant_domain_id|domain_id)\\)" matches "${source}")
list(LENGTH matches count)
if(NOT count EQUAL 3)
    message(FATAL_ERROR "Unexpected XRCE participant creation code")
endif()
string(REGEX REPLACE "new FastDDSParticipant\\((participant_domain_id|domain_id)\\)" "new FastDDSParticipant(chuyun_host_domain(\\1))" source "${source}")
file(WRITE "${file}" "${source}")
