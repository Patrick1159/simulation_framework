// SAKF pilot, stage 1: replay the U-depth detector (umap/umap_core.h, scot-v2 rewrite of v1) on the RAW aligned-depth
// stream (sensor_msgs/Image 16UC1, mm) of a real bag. Adapted from DOA/src/umap/test/umap_replay.cpp (which expects
// compressedDepth + TF); here no TF and no ground removal (the real bags have no /tf).
// Output: OUT_DIR/detections.csv  t (image header stamp), det_id, cx,cy,cz (box centre, optical frame, m), width,height,thickness
//         (box extent in m, same quantities the tracker uses as measurement), peak, d_front.
// Build (in scot:noetic): see run_pilot.sh
#include <umap/umap_core.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/Image.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <map>
#include <string>

int main(int argc, char** argv) {
    if (argc < 3) { std::fprintf(stderr, "usage: sakf_detect BAG OUT_DIR [key=value ...]\n"); return 2; }
    const std::string bag_path = argv[1], out_dir = argv[2];
    std::map<std::string, std::string> kv;
    for (int i = 3; i < argc; ++i) { const std::string a = argv[i]; const size_t e = a.find('='); if (e == std::string::npos) return 2; kv[a.substr(0, e)] = a.substr(e + 1); }
    auto num = [&](const char* k, double d) { auto it = kv.find(k); return it == kv.end() ? d : std::atof(it->second.c_str()); };
    auto str = [&](const char* k, const std::string& d) { auto it = kv.find(k); return it == kv.end() ? d : it->second; };
    umapParams p;
    p.min_height_m = static_cast<float>(num("min_height_m", 0.30));
    p.min_thickness_m = static_cast<float>(num("min_thickness_m", 0.40));
    p.min_dist = 0.f;
    p.fx = static_cast<float>(num("fx", 605.3289)); p.fy = static_cast<float>(num("fy", 603.8844));
    p.px = static_cast<float>(num("px", 325.5772)); p.py = static_cast<float>(num("py", 242.6686));
    p.max_dist = static_cast<float>(num("max_dist", 6.0));
    p.hist_size = static_cast<int>(num("hist_size", 150));
    p.min_width_m = static_cast<float>(num("min_width_m", 0.20));
    p.min_length_floor_px = static_cast<int>(num("floor_px", 4));
    p.ground_removal = false;
    const std::string depth_topic = str("depth_topic", "/d400/aligned_depth_to_color/image_raw");
    std::string dir = "mkdir -p " + out_dir;
    if (std::system(dir.c_str()) != 0) return 2;
    FILE* fd = std::fopen((out_dir + "/detections.csv").c_str(), "w");
    FILE* ff = std::fopen((out_dir + "/frames.csv").c_str(), "w");
    std::fprintf(fd, "t,det_id,cx,cy,cz,width,height,thickness,peak,d_front\n");
    std::fprintf(ff, "t,n_det\n");
    std::fprintf(stderr, "params: max_dist %.1f hist %d min_width_m %.2f floor %d min_height_m %.2f min_thick %.2f fx %.1f\n",
                 p.max_dist, p.hist_size, p.min_width_m, p.min_length_floor_px, p.min_height_m, p.min_thickness_m, p.fx);
    rosbag::Bag bag(bag_path);
    rosbag::View vw(bag, rosbag::TopicQuery(std::vector<std::string>{depth_topic}));
    int n_frames = 0, n_det_total = 0;
    for (const auto& m : vw) {
        auto im = m.instantiate<sensor_msgs::Image>();
        if (!im || im->encoding != "16UC1") continue;
        cv::Mat raw(im->height, im->width, CV_16UC1);
        for (uint32_t v = 0; v < im->height; ++v) std::memcpy(raw.ptr(v), &im->data[v * im->step], im->width * 2);
        cv::Mat depth(raw.size(), CV_32F);
        for (int v = 0; v < raw.rows; ++v)
            for (int u = 0; u < raw.cols; ++u) {
                const uint16_t q = raw.at<uint16_t>(v, u);
                depth.at<float>(v, u) = q ? q * 0.001f : std::numeric_limits<float>::quiet_NaN();
            }
        cv::Mat gm;
        cv::Mat hist = umap::generateHistogram(depth, gm, p);
        umap::blurHistogram(hist);
        std::vector<cv::Rect> boxes_U = umap::extractUVBoxes(hist, p);
        int id = 0, n_det = 0;
        for (const cv::Rect& bb : boxes_U) {
            umap::BoxMembers mem;
            if (!umap::boxMembers(depth, gm, bb, p, mem)) continue;
            const float dn = mem.d_front;
            umap::BoxGeometry g;
            if (!umap::boxGeometryFromUVBox(bb.x, bb.width, mem.y_up, mem.y_down, dn / p.depth_factor,
                                            (mem.d_front + mem.thickness) / p.depth_factor, p.fx, p.fy, p.px, p.py, g)) continue;
            double peak = 0;
            cv::Rect r = bb & cv::Rect(0, 0, hist.cols, hist.rows);
            if (r.area() > 0) cv::minMaxLoc(hist(r), nullptr, &peak);
            std::fprintf(fd, "%.6f,%d,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.4f,%.3f\n", im->header.stamp.toSec(), id++, g.x, g.y, g.z,
                         g.x_width, g.y_width, g.z_width, peak, dn);
            ++n_det;
        }
        std::fprintf(ff, "%.6f,%d\n", im->header.stamp.toSec(), n_det);
        n_det_total += n_det; ++n_frames;
    }
    std::fclose(fd); std::fclose(ff);
    std::fprintf(stderr, "frames %d detections %d (%.2f / frame)\n", n_frames, n_det_total, n_frames ? double(n_det_total) / n_frames : 0.0);
    return 0;
}
