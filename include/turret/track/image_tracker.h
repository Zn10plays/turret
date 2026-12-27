#pragma once
// Finds one target from picture to picture. Knows nothing of cameras, angles
// or time: positions are pixels of the picture given.
//
// A correlation filter recognises the target. Where the target also stands out
// from a plain background, its outline gives centre and size more exactly and
// keeps the filter from drifting off it; before trees or a horizon the filter
// goes on alone.

#include "turret/track/blob.h"
#include "turret/track/correlation.h"
#include "turret/track/window.h"

namespace turret::track {

class ImageTracker {
public:
    struct Found {
        bool ok = false;
        double x = 0, y = 0;             // centre
        double width = 0, height = 0;
        double confidence = 0;           // 0..1
        double sigma = 1;                // likely error, pixels
        bool outline = false;            // measured by its outline
        bool partly = false;             // partly outside the picture
        double aspect = 0;               // width / height of the outline, even of a wrong one
    };

    // Take what is at (or next to) this point as the target. False if there is
    // nothing with any contrast.
    bool Start(const GrayImage& image, double x, double y);
    // Look around (x, y), where it should be now. radius > 0: also further
    // away, at so many places per call; repeat it to cover everything.
    Found Find(const GrayImage& image, double x, double y, double radius = 0, int places = 2);
    // The last Find() was right: adapt to how the target looks now. `dt`:
    // seconds since the last picture.
    void Accept(const GrayImage& image, const Found& f, double dt);

    double size() const { return size_; }     // diameter, pixels

private:
    Found Look(const GrayImage& image, double x, double y, bool far);
    bool HasStructure(const GrayImage& image, double x, double y);   // size_ around this point
    double Cells() const;         // wanted size of the target in the window
    void Choose(const GrayImage& image, double x, double y);   // scale for this size, learn anew

    CorrelationFilter filter_;
    BlobFinder blobs_;
    Window window_;
    double size_ = 0, width_ = 0, height_ = 0;
    double ratio_ = 1;            // window scale / size: how the filter has learned the target
    double contrast_ = 0;         // sign only matters
    double aspect_ = 1;           // width / height
    bool has_outline_ = false;    // at the start: refuse look-alikes without one when searching
    double outlined_ = 0;         // share of the last pictures in which it had one
    int step_ = 0;                // of the search
    bool larger_ = true;          // the other scale to try next; the same again after a success
    double unlearned_ = 0;        // seconds seen since the filter last learned
    double grow_ = 1;             // found larger (> 1) or smaller, without an outline
};

}  // namespace turret::track
