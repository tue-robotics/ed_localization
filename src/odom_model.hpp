#ifndef ED_LOCALIZATION_ODOM_MODEL_HPP_
#define ED_LOCALIZATION_ODOM_MODEL_HPP_

#include "particle_filter.hpp"
#include <geolib/datatypes.hpp>
#include <geolib/math_types.hpp>

#include <tue/config/configuration.hpp>

class OdomModel
{

public:
    OdomModel();

    ~OdomModel() = default;

    void configure(tue::Configuration config);

    void updatePoses(const geo::Transform2& movement, ParticleFilter& pf) const;

private:
    double alpha1_;
    double alpha2_;
    double alpha3_;
    double alpha4_;
    double alpha5_;
};

#endif
