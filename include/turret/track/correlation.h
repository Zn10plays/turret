#pragma once
// Correlation filter (MOSSE; the same as a KCF with a linear kernel): learns
// what the target and its surroundings look like and finds them again in a
// window. Brightness and contrast don't matter, as every window is normalised.
// Two 128x128 transforms to find, one to learn.

#include <opencv2/core.hpp>

#include "turret/track/window.h"

namespace turret::track {

class CorrelationFilter {
public:
    CorrelationFilter();

    struct Match {
        double dx = 0, dy = 0;   // from the middle of the window, cells
        double peak = 0;         // about 1 = looks as learned
        // Peak to sidelobe ratio: how far the best place stands out from all
        // others. Noise alone gives 4 to 5, a clear match over 10.
        double psr = 0;
    };

    // The target is in the middle of the window. rate 1 forgets everything
    // learned before.
    void Learn(const Window& w, double rate);
    Match Find(const Window& w);
    bool learned() const { return learned_; }

private:
    void Transform(const Window& w);   // -> spectrum_

    cv::Mat1f hann_, input_, response_;
    cv::Mat2f wanted_, spectrum_, product_, numerator_;
    cv::Mat1f denominator_;
    bool learned_ = false;
};

}  // namespace turret::track
