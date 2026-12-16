#ifndef ED_TF_LOCALIZATION_PLUGIN_HPP_
#define ED_TF_LOCALIZATION_PLUGIN_HPP_

#include <ed/plugin.hpp>

#include <geolib/datatypes.hpp>
#include <geolib/sensors/LaserRangeFinder.hpp>

#include <memory>

class LocalizationTFPlugin : public ed::Plugin
{

public:
    LocalizationTFPlugin();

    ~LocalizationTFPlugin() override;

    void configure(tue::Configuration config) override;

    void process(const ed::WorldModel& world, ed::UpdateRequest& req) override;

private:
    std::string robot_name_;
};

#endif
