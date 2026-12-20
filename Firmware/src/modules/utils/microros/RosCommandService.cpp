#include "RosCommandService.h"

#ifdef SMOOTHIE_MICROROS
#include <cstring>
#include <new>

#include <rcl/service.h>

// Generated in the build folder (Rakefile): typed storage, NOT_READY replies
// and the service indexes of the entity table.
#include "RosServiceReplies.inc"
#include "MotionCore.h"
#include "MotionPayload.h"

using SmoothieCommand::Status;

static_assert(static_cast<uint16_t>(Status::NotReady) == smoothie_interfaces__msg__Status__NOT_READY, "Status mirror");
static_assert(static_cast<uint16_t>(Status::HistoryExpired) == smoothie_interfaces__msg__Status__HISTORY_EXPIRED,
              "Status mirror");
static_assert(static_cast<uint8_t>(SmoothieCommand::Ingress::Rejected) == smoothie_interfaces__msg__Receipt__REJECTED,
              "Ingress mirror");
static_assert(static_cast<uint8_t>(SmoothieCommand::Admission::Rejected) ==
              smoothie_interfaces__msg__RequestOutcome__ADMISSION_REJECTED, "Admission mirror");
static_assert(SmoothieCommand::control_release == smoothie_interfaces__srv__Control_Request__RELEASE, "Control mirror");

namespace {
// Copies text into bound storage, truncated to its capacity.
void set_text(rosidl_runtime_c__String &s, const char *text)
{
    if (s.data == nullptr || s.capacity == 0) return;
    size_t n = text ? std::strlen(text) : 0;
    if (n > s.capacity - 1) n = s.capacity - 1;
    if (n) std::memcpy(s.data, text, n);
    s.data[n] = '\0';
    s.size = n;
}

void copy_key(smoothie_interfaces__msg__RequestKey &to, const SmoothieCommand::RequestKey &from)
{
    std::memcpy(to.client_session, from.session, sizeof to.client_session);
    to.sequence = from.sequence;
}

SmoothieCommand::RequestKey key_of(const smoothie_interfaces__msg__RequestKey &from)
{
    SmoothieCommand::RequestKey key{};
    std::memcpy(key.session, from.client_session, sizeof key.session);
    key.sequence = from.sequence;
    return key;
}
}  // namespace

RosCommandService::RosCommandService(CommandInbox &inbox, const uint8_t *boot_id, const Info &info, uint64_t (*now_ms)())
    : inbox_(inbox), boot_id_(boot_id), info_(info), now_ms_(now_ms)
{
}

void RosCommandService::install(RosBoardStack &stack)
{
    stack.set_service_handler(ros_service_GetInfo, get_info, this);
    stack.set_service_handler(ros_service_GetRequest, get_request, this);
    stack.set_service_handler(ros_service_Control, control, this);
}

bool RosCommandService::get_info(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosCommandService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__GetInfo_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const bool compatible = request->value.interface_major == interface_major;
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__GetInfo_Response();
    response->bind();
    auto &r = response->value;
    // A different major still receives the identity so the client can report it.
    r.result.status = compatible ? static_cast<uint16_t>(smoothie_interfaces__msg__Status__OK)
                                 : static_cast<uint16_t>(smoothie_interfaces__msg__Status__UNSUPPORTED);
    auto &info = r.info;
    set_text(info.firmware_version, self->info_.firmware_version);
    info.interface_major = interface_major;
    info.interface_minor = interface_minor;
    set_text(info.board_variant, self->info_.board_variant);
    std::memcpy(info.boot_id, self->boot_id_, sizeof info.boot_id);
    info.resource_count = self->info_.resource_count;
    info.publisher_capacity = static_cast<uint16_t>(RosEntities::defined_publishers());
    info.service_capacity = static_cast<uint16_t>(ros_service_count);
    info.request_history_capacity = OperationTracker::ordinary_count;
    // Operations (motion, T07) are retained in a ring of op_capacity; the
    // digests and machine/session state fields stay zero for now.
    info.operation_history_capacity = OperationMirror::capacity;
    info.client_session_capacity = OperationTracker::session_count;
    info.config_generation = self->info_.config_generation;
    info.registry_generation = self->info_.registry_generation;
    return rcl_send_response(service, &id, &r) == RCL_RET_OK;
}

bool RosCommandService::get_request(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosCommandService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__GetRequest_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const SmoothieCommand::RequestKey key = key_of(request->value.request);
    const bool this_boot = SmoothieCommand::same_id(request->value.expected_boot_id, self->boot_id_);
    OperationTracker::Outcome outcome{};
    const Status status = this_boot ? self->inbox_.lookup(key, outcome, self->now_ms_()) : Status::BootChanged;

    auto *response = new (buffer) Storage_smoothie_interfaces__srv__GetRequest_Response();
    response->bind();
    auto &r = response->value;
    r.result.status = static_cast<uint16_t>(status);
    auto &o = r.outcome;
    copy_key(o.request, key);
    if (status == Status::Ok) {
        o.ingress = smoothie_interfaces__msg__Receipt__QUEUED;
        o.admission = static_cast<uint8_t>(outcome.admission);
        o.opcode = outcome.opcode;
        o.result.status = static_cast<uint16_t>(outcome.status);
        if (outcome.operation) {
            std::memcpy(o.operation.boot_id, self->boot_id_, sizeof o.operation.boot_id);
            o.operation.sequence = outcome.operation;
        }
        if (outcome.lease_id) {
            std::memcpy(o.lease.boot_id, self->boot_id_, sizeof o.lease.boot_id);
            o.lease.lease_id = outcome.lease_id;
            o.lease.epoch = outcome.lease_epoch;
            o.lease_expiry_ms = outcome.lease_expiry_ms;
        }
        o.apply_stage = outcome.admission == SmoothieCommand::Admission::Accepted && outcome.status == Status::Ok
                            ? static_cast<uint8_t>(smoothie_interfaces__msg__RequestOutcome__APPLIED_COMMAND)
                            : static_cast<uint8_t>(smoothie_interfaces__msg__RequestOutcome__NOT_APPLIED);
        o.retention_deadline_ms = outcome.retention_deadline_ms;
    }
    return rcl_send_response(service, &id, &r) == RCL_RET_OK;
}

bool RosCommandService::control(void *context, rcl_service_t *service, unsigned char *buffer)
{
    auto *self = static_cast<RosCommandService *>(context);
    rmw_request_id_t id;
    auto *request = new (buffer) Storage_smoothie_interfaces__srv__Control_Request();
    request->bind();
    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;
    const auto &q = request->value;
    const auto &h = q.header;

    // Everything the reply and the inbox need is copied out before the
    // response overlays the request in the shared buffer.
    CommandInbox::Envelope e{};
    e.key = key_of(h.request);
    std::memcpy(e.expected_boot_id, h.expected_boot_id, sizeof e.expected_boot_id);
    std::memcpy(e.lease.boot_id, h.lease.boot_id, sizeof e.lease.boot_id);
    e.lease.lease_id = h.lease.lease_id;
    e.lease.epoch = h.lease.epoch;
    e.valid_for_ms = h.valid_for_ms;
    e.control = true;
    e.control_operation = q.operation;
    e.lease_duration_ms = q.requested_duration_ms ? q.requested_duration_ms : self->info_.default_lease_ms;
    e.opcode = SmoothieCommand::opcode(ros_service_Control, q.operation);
    const bool well_formed = request->valid() && h.interface_major == interface_major &&
                             q.operation >= SmoothieCommand::control_acquire &&
                             q.operation <= SmoothieCommand::control_release;
    // Canonical hash of validated fields only, never the padded struct.
    SmoothieCommand::PayloadHash hash;
    hash.scalar(h.interface_major);
    hash.bytes(h.expected_boot_id, sizeof h.expected_boot_id);
    hash.scalar(h.registry_generation);
    hash.bytes(h.lease.boot_id, sizeof h.lease.boot_id);
    hash.scalar(h.lease.lease_id);
    hash.scalar(h.lease.epoch);
    hash.scalar(h.valid_for_ms);
    hash.scalar(q.operation);
    if (well_formed) {
        hash.scalar(q.client_label.size);
        hash.bytes(q.client_label.data, q.client_label.size);
    }
    hash.scalar(q.requested_duration_ms);
    e.hash = hash.value;

    CommandInbox::Receipt receipt{SmoothieCommand::Ingress::Rejected, Status::Invalid, CommandInbox::no_slot};
    if (well_formed) {
        receipt = self->inbox_.try_submit(e, self->now_ms_());
        // The envelope is the whole payload of a Control request.
        if (receipt.ingress == SmoothieCommand::Ingress::Queued) self->inbox_.commit(receipt.slot);
    }
    auto *response = new (buffer) Storage_smoothie_interfaces__srv__Control_Response();
    response->bind();
    auto &r = response->value.receipt;
    r.ingress = static_cast<uint8_t>(receipt.ingress);
    r.status = static_cast<uint16_t>(receipt.status);
    copy_key(r.request, e.key);
    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;
}
#endif
