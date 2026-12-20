#include "RosServiceStorage.inc"
#include <cstring>

extern void bind_all_service_storage();

int main()
{
    bind_all_service_storage();
    Storage_smoothie_interfaces__srv__ListResources_Response page;
    page.bind();
    auto &value = page.value;
    if(value.resources.size || value.resources.capacity != 4 || !value.resources.data) return 1;
    if(value.result.detail.capacity != 97 || value.result.detail.size || value.result.detail.data[0]) return 2;
    for(size_t i = 0; i < 4; ++i) {
        auto &resource = value.resources.data[i];
        if(resource.id.capacity != 33 || resource.limits.capacity != 8 || resource.limits.size) return 3;
        for(size_t j = 0; j < 8; ++j) {
            auto &limit = resource.limits.data[j];
            if(limit.name.capacity != 33 || limit.value.text_value.capacity != 97) return 4;
            // Write the full declared string plus terminator, including the
            // last nested element. Sanitizers catch overlapping/short backing.
            std::memset(limit.value.text_value.data, 'x', 96);
            limit.value.text_value.data[96] = '\0';
            limit.value.text_value.size = 96;
        }
    }
    if(value.resources.data[0].id.data == value.resources.data[1].id.data) return 5;
    if(value.resources.data[0].limits.data == value.resources.data[1].limits.data) return 6;
    value.resources.size = 4;
    page.bind();
    if(value.resources.size || value.resources.data[3].limits.data[7].value.text_value.size ||
       value.resources.data[3].limits.data[7].value.text_value.data[0]) return 7;
    Storage_smoothie_interfaces__srv__Move_Request move;
    move.bind();
    if(move.value.targets.capacity != 6 || move.value.targets.size || move.value.coordinate_frame.capacity != 33) return 8;
    for(size_t i = 0; i < 6; ++i) {
        auto &target = move.value.targets.data[i];
        if(target.resource_id.capacity != 33 || target.position != 0) return 9;
        std::memset(target.resource_id.data, 'y', 32);
        target.resource_id.data[32] = '\0';
    }
    Storage_smoothie_interfaces__srv__GetOperation_Response operation;
    operation.bind();
    if(operation.value.status.output_tail.capacity != 257) return 10;
    Storage_smoothie_interfaces__srv__Home_Request home;
    home.bind();
    if(home.value.axis_ids.capacity != 6 || home.value.axis_ids.size) return 11;
    for(size_t i = 0; i < 6; ++i) {
        auto &axis = home.value.axis_ids.data[i];
        if(axis.capacity != 33 || axis.size || axis.data[0]) return 12;
        std::memset(axis.data, 'z', 32);
        axis.data[32] = '\0';
        if(i && axis.data == home.value.axis_ids.data[i - 1].data) return 13;
    }
    home.bind();
    if(!home.valid()) return 40;
    home.value.axis_ids.size = 7;
    if(home.valid()) return 41;
    home.bind(); home.value.axis_ids.size = 1;
    home.value.axis_ids.data[0].size = 33;
    if(home.valid()) return 42;
    home.bind(); home.value.axis_ids.size = 1;
    home.value.axis_ids.data[0].data[0] = 'x';
    if(home.valid()) return 43;
    home.bind(); home.value.axis_ids.data = nullptr;
    if(home.valid()) return 44;
    home.bind(); home.value.axis_ids.size = 1;
    home.value.axis_ids.data[0].data = nullptr;
    if(home.valid()) return 45;
    page.bind(); page.value.resources.size = 4;
    page.value.resources.data[3].limits.size = 8;
    auto &nested = page.value.resources.data[3].limits.data[7].value.text_value;
    nested.size = 96;
    std::memset(nested.data, 'a', 96); nested.data[96] = '\0';
    if(!page.valid()) return 46;
    nested.capacity = 1000;
    if(page.valid()) return 47;
    page.bind();
    if(!page.valid()) return 48;
    return 0;
}
