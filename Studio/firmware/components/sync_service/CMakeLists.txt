get_filename_component(REPO "${CMAKE_CURRENT_LIST_DIR}/../../../.." ABSOLUTE)
idf_component_register(SRCS "sync_service.c"
    INCLUDE_DIRS "include" "${REPO}/CANComm"
    PRIV_INCLUDE_DIRS "${REPO}/CANComm/CANopen" "${REPO}/ServoDrive/AvatarM"
    PRIV_REQUIRES can_protocol)
