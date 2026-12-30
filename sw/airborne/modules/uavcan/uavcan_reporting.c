#include "uavcan.h"
#include "mcu_periph/can.h"
#include "modules/core/threads.h"
#include "uavcan.protocol.NodeStatus.h"
#include "uavcan.protocol.GetNodeInfo_req.h"
#include "uavcan.protocol.GetNodeInfo_res.h"
#include "mcu_periph/sys_time.h"
#include "generated/airframe.h"
#include "uavcan_reporting.h"
#include "uavcan/uavcan_allocator.h"

#define AC_CAN_NAME_PREFIX "org.pprz."

static uavcan_event node_info_ev;
static uavcan_event node_status_ev;

char ac_can_name[50] = {0};
uint8_t ac_can_name_len = 0;

static void node_info_cb(struct uavcan_iface_t *iface, CanardRxTransfer *transfer);
static void node_status_cb(struct uavcan_iface_t *iface, CanardRxTransfer *transfer);
static void get_uavcan_status(struct uavcan_protocol_NodeStatus* status);
static void get_uavcan_software_version (struct uavcan_protocol_SoftwareVersion* software_version);
static void get_uavcan_hardware_version(struct uavcan_protocol_HardwareVersion* hardware_version);


void uavcan_init_reporting() {
  size_t prefix_len = Min(strlen(AC_CAN_NAME_PREFIX), sizeof ac_can_name);
  memcpy(ac_can_name, AC_CAN_NAME_PREFIX, prefix_len);
  ac_can_name_len = Min(prefix_len + strlen(AIRFRAME_NAME), sizeof ac_can_name);
  memcpy(ac_can_name+prefix_len, AIRFRAME_NAME, ac_can_name_len-prefix_len);

  uavcan_bind_service(UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_SIGNATURE,
                      CanardTransferTypeRequest, &node_info_ev, node_info_cb);
  uavcan_bind(UAVCAN_PROTOCOL_NODESTATUS_ID, UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE, &node_status_ev, node_status_cb);
}

/**
 * request uniq_id of all nodes on the bus.
 * Since nodes must periodicaly send a NodeStatus message, its a good place to do it.
 */
static void node_status_cb(struct uavcan_iface_t *iface, CanardRxTransfer *transfer) {
  if(!uavcan_get_node_id_mapping(transfer->source_node_id)) {
    request_node_info(iface, transfer->source_node_id);
  }
}

void uavcan_reporting(void) {
  struct uavcan_protocol_NodeStatus report;
  get_uavcan_status(&report);

  uint8_t buffer[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
  uint32_t total_size = uavcan_protocol_NodeStatus_encode(&report, buffer);
  
#if UAVCAN_USE_CAN1
  uavcan_broadcast(&uavcan1, UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE, UAVCAN_PROTOCOL_NODESTATUS_ID, CANARD_TRANSFER_PRIORITY_MEDIUM, buffer, total_size);
#endif
#if UAVCAN_USE_CAN2
  uavcan_broadcast(&uavcan2, UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE, UAVCAN_PROTOCOL_NODESTATUS_ID, CANARD_TRANSFER_PRIORITY_MEDIUM, buffer, total_size);
#endif
}


static void get_uavcan_status(struct uavcan_protocol_NodeStatus* status) {
  status->uptime_sec = (uint32_t)get_sys_time_float();
  status->health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
  status->mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
  status->sub_mode = 0;
  status->vendor_specific_status_code = 0;
}

static void get_uavcan_software_version (struct uavcan_protocol_SoftwareVersion* software_version) {
  software_version->major = 6;
  software_version->minor = 0;
  software_version->optional_field_flags = 0;
  software_version->vcs_commit = 0;
  software_version->image_crc = 0;
}

static void get_uavcan_hardware_version(struct uavcan_protocol_HardwareVersion* hardware_version) {
  hardware_version->major = 2;
  hardware_version->minor = 1;
  memset(hardware_version->unique_id, 0, sizeof(hardware_version->unique_id));
  hardware_version->certificate_of_authenticity.len = 0;
}



static void node_info_cb(struct uavcan_iface_t *iface, CanardRxTransfer *transfer __attribute__((unused))) {
  struct uavcan_protocol_GetNodeInfoResponse msg;
  get_uavcan_status(&msg.status);
  get_uavcan_software_version(&msg.software_version);
  get_uavcan_hardware_version(&msg.hardware_version);
  uint8_t len = Min(sizeof(msg.name.data), ac_can_name_len);
  strncpy((char*)msg.name.data, ac_can_name, len);
  msg.name.len = len;

  uint8_t buffer[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE];
  uint32_t total_size = uavcan_protocol_GetNodeInfoResponse_encode(&msg, buffer);

  CanardTxTransfer resp_transfer;
  canardInitTxTransfer(&resp_transfer);
  resp_transfer.data_type_signature = UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_SIGNATURE;
  resp_transfer.data_type_id = UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID;
  resp_transfer.inout_transfer_id = &transfer->transfer_id;
  resp_transfer.priority = CANARD_TRANSFER_PRIORITY_MEDIUM;
  resp_transfer.payload = buffer;
  resp_transfer.payload_len = total_size;

  uavcan_response(iface, transfer->source_node_id, &resp_transfer);
}


