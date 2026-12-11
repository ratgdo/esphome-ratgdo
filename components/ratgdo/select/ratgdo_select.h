#pragma once

#include "../ratgdo.h"
#include "esphome/components/select/select.h"
#include "esphome/core/component.h"

namespace esphome::ratgdo {

enum SelectType : uint8_t {
    RATGDO_LOG_LEVEL,
};

class RATGDOSelect : public select::Select, public RATGDOClient, public Component {
public:
    void dump_config() override;
    void setup() override;
    void set_select_type(SelectType select_type) { this->select_type_ = select_type; }

protected:
    void control(size_t index) override;

    SelectType select_type_ { SelectType::RATGDO_LOG_LEVEL };
};

} // namespace esphome::ratgdo
