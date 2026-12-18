#pragma once
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace edgefit {
using Quad=std::vector<cv::Point2f>;
struct Parameters {
    double edge_trim=.15;
    double sample_step_px=.25;
    double minimum_encoded_contrast=.08;
    double minimum_half_span_px=1.5;
    double maximum_half_span_px=4.;
    double half_span_modules=.75;
    int modules_per_side=6;
    int minimum_profiles=12;
    int maximum_profiles=96;
    int minimum_crossings=6;
    double minimum_crossing_fraction=.5;
    double maximum_line_rms_px=.5;
    double maximum_angle_deg=12.;
    double maximum_corner_shift_fraction=.15;
    double minimum_corner_shift_limit_px=2.5;
};
struct Edge {
    int profiles=0;
    int inliers=0;
    double rms=0;
    double contrast_mean=0;
    cv::Point2d origin, direction;
    std::vector<cv::Point2f> raw_crossings;
};
struct Result {
    bool ok=false;
    std::string error;
    Quad corners;
    std::array<Edge,4> edges;
    double maximum_shift_px=0;
};
class Sampler {
    const cv::Mat& image_;
    std::array<double,256> lut_{};
    double at(int x,int y) const {
        if(image_.channels()==1) return lut_[image_.at<unsigned char>(y,x)];
        auto bgr=image_.at<cv::Vec3b>(y,x);
        // Same coefficients for both branches; invert each channel before mixing.
        return .114*lut_[bgr[0]]+.587*lut_[bgr[1]]+.299*lut_[bgr[2]];
    }
public:
    explicit Sampler(const cv::Mat& image,bool linear):image_(image) {
        CV_Assert(image.depth()==CV_8U&&(image.channels()==1||image.channels()==3));
        for(int i=0;i<256;i++){
            double x=i/255.;lut_[i]=!linear?x:x<=.04045?x/12.92:std::pow((x+.055)/1.055,2.4);
        }
    }
    bool sample(cv::Point2d p,double& value) const {
        if(!std::isfinite(p.x)||!std::isfinite(p.y)||p.x<0||p.y<0||p.x>=image_.cols-1||p.y>=image_.rows-1)return false;
        int x=static_cast<int>(std::floor(p.x)),y=static_cast<int>(std::floor(p.y));double a=p.x-x,b=p.y-y;
        value=(1-b)*((1-a)*at(x,y)+a*at(x+1,y))+b*((1-a)*at(x,y+1)+a*at(x+1,y+1));
        return true;
    }
};
inline double cross(cv::Point2d a,cv::Point2d b){return a.x*b.y-a.y*b.x;}
inline double median(std::vector<double> x){std::sort(x.begin(),x.end());return x.size()%2?x[x.size()/2]:.5*(x[x.size()/2-1]+x[x.size()/2]);}
inline std::vector<cv::Point2d> undistort(const std::vector<cv::Point2d>& p,const cv::Mat& K,const cv::Mat& D){
    std::vector<cv::Point2d> out;cv::undistortPoints(p,out,K,D,cv::noArray(),K,cv::TermCriteria(3,100,1e-12));return out;
}
inline std::vector<cv::Point2d> distort(const std::vector<cv::Point2d>& p,const cv::Mat& K,const cv::Mat& D){
    std::vector<cv::Point3d> rays;for(auto q:p)rays.emplace_back((q.x-K.at<double>(0,2))/K.at<double>(0,0),(q.y-K.at<double>(1,2))/K.at<double>(1,1),1.);
    std::vector<cv::Point2d> out;cv::projectPoints(rays,cv::Vec3d(0,0,0),cv::Vec3d(0,0,0),K,D,out);return out;
}
inline bool fit_line(const std::vector<cv::Point2d>& points,cv::Point2d expected,const Parameters& params,Edge& edge,std::string& error){
    std::vector<cv::Point2f> p;for(auto v:points)p.emplace_back(v.x,v.y);
    if(p.size()<static_cast<size_t>(params.minimum_crossings)){error="too_few_crossings";return false;}
    cv::Vec4f l;cv::fitLine(p,l,cv::DIST_HUBER,0,.001,.001);cv::Point2d direction(l[0],l[1]),origin(l[2],l[3]);
    std::vector<double> residuals;for(auto v:points)residuals.push_back(std::abs(cross(v-origin,direction)));
    double centre=median(residuals);std::vector<double> deviations;for(double r:residuals)deviations.push_back(std::abs(r-centre));
    double cutoff=std::max(.25,centre+3*1.4826*median(deviations));std::vector<cv::Point2f> inliers;
    for(size_t i=0;i<p.size();i++)if(residuals[i]<=cutoff)inliers.push_back(p[i]);
    if(inliers.size()<static_cast<size_t>(params.minimum_crossings)||inliers.size()<params.minimum_crossing_fraction*edge.profiles){error="insufficient_line_support";return false;}
    cv::fitLine(inliers,l,cv::DIST_L2,0,.001,.001);direction={l[0],l[1]};origin={l[2],l[3]};double sum=0;
    for(auto v:inliers)sum+=std::pow(cross(cv::Point2d(v)-origin,direction),2);
    edge.rms=std::sqrt(sum/inliers.size());edge.origin=origin;edge.direction=direction;edge.inliers=static_cast<int>(inliers.size());
    if(edge.rms>params.maximum_line_rms_px){error="edge_not_straight_enough";return false;}
    if(std::abs(direction.dot(expected))<std::cos(params.maximum_angle_deg*CV_PI/180.)){error="edge_angle_inconsistent_with_seed";return false;}
    return true;
}
inline Result refine(const Sampler& sampler,const Sampler& encoded,const Quad& coarse,const cv::Mat& K,const cv::Mat& D,const Parameters& params={}){
    Result result;result.corners=coarse;
    try{
        if(coarse.size()!=4||!cv::isContourConvex(coarse)||cv::contourArea(coarse,true)<=0){result.error="invalid_seed_quad";return result;}
        for(auto p:coarse)if(!std::isfinite(p.x)||!std::isfinite(p.y)){result.error="nonfinite_seed";return result;}
        double minimum_side=1e30;for(int e=0;e<4;e++)minimum_side=std::min(minimum_side,cv::norm(coarse[e]-coarse[(e+1)%4]));
        if(minimum_side<6){result.error="seed_too_small";return result;}
        std::vector<cv::Point2d> raw;for(auto p:coarse)raw.emplace_back(p.x,p.y);auto ideal=undistort(raw,K,D);
        double span=std::clamp(minimum_side/params.modules_per_side*params.half_span_modules,params.minimum_half_span_px,params.maximum_half_span_px);
        int half=static_cast<int>(std::ceil(span/params.sample_step_px));double step=span/half;
        for(int e=0;e<4;e++){
            auto delta=ideal[(e+1)%4]-ideal[e];double length=cv::norm(delta);if(!std::isfinite(length)||length<1e-6){result.error="invalid_undistorted_seed_edge";return result;}auto direction=delta/length;cv::Point2d outward(direction.y,-direction.x);
            int count=std::clamp(static_cast<int>(std::ceil(length*(1-2*params.edge_trim))),params.minimum_profiles,params.maximum_profiles);
            auto& diagnostic=result.edges[e];diagnostic.profiles=count;
            std::vector<cv::Point2d> seeds;for(int i=0;i<count;i++){
                double f=params.edge_trim+(1-2*params.edge_trim)*(i+.5)/count;auto p=ideal[e]+delta*f;
                seeds.push_back(p);seeds.push_back(p+direction*.25);seeds.push_back(p+outward*.25);
            }
            auto curved=distort(seeds,K,D);double contrast_sum=0;
            for(int i=0;i<count;i++){
                auto centre=curved[3*i];auto tangent=curved[3*i+1]-centre;double norm=cv::norm(tangent);if(norm<1e-8)continue;tangent/=norm;
                cv::Point2d normal(tangent.y,-tangent.x);if(normal.dot(curved[3*i+2]-centre)<0)normal=-normal;
                std::vector<double> values,original;bool valid=true;
                for(int j=-half;j<=half;j++){
                    double v,o;auto p=centre+normal*(j*step);
                    if(!sampler.sample(p,v)||!encoded.sample(p,o)){valid=false;break;}values.push_back(v);original.push_back(o);
                }
                if(!valid)continue;
                size_t plateau=std::max<size_t>(2,values.size()/5);
                auto level=[plateau](const std::vector<double>& x,bool high){return high?median(std::vector<double>(x.end()-plateau,x.end())):median(std::vector<double>(x.begin(),x.begin()+plateau));};
                double black=level(values,false),white=level(values,true),contrast=level(original,true)-level(original,false);
                if(contrast<params.minimum_encoded_contrast||white-black<=1e-6)continue;
                double threshold=.5*(black+white),best=1e30,location=0;
                for(size_t j=0;j+1<values.size();j++)if(values[j]<=threshold&&values[j+1]>=threshold&&values[j+1]-values[j]>1e-8){
                    double t=(static_cast<double>(j)-half+(threshold-values[j])/(values[j+1]-values[j]))*step;
                    if(std::abs(t)<best){best=std::abs(t);location=t;}
                }
                if(best==1e30)continue;
                auto crossing=centre+normal*location;diagnostic.raw_crossings.emplace_back(crossing.x,crossing.y);contrast_sum+=contrast;
            }
            diagnostic.contrast_mean=diagnostic.raw_crossings.empty()?0:contrast_sum/diagnostic.raw_crossings.size();
            std::vector<cv::Point2d> crossings;for(auto p:diagnostic.raw_crossings)crossings.emplace_back(p.x,p.y);
            if(crossings.size()<static_cast<size_t>(params.minimum_crossings)){result.error="edge_"+std::to_string(e)+":too_few_crossings";return result;}
            auto straight=undistort(crossings,K,D);
            if(!fit_line(straight,direction,params,diagnostic,result.error)){result.error="edge_"+std::to_string(e)+":"+result.error;return result;}
        }
        std::vector<cv::Point2d> intersections;
        for(int i=0;i<4;i++){
            auto& a=result.edges[(i+3)%4];auto& b=result.edges[i];double denominator=cross(a.direction,b.direction);
            if(std::abs(denominator)<.1){result.error="nearly_parallel_adjacent_edges";return result;}
            double t=cross(b.origin-a.origin,b.direction)/denominator;intersections.push_back(a.origin+a.direction*t);
        }
        auto refined=distort(intersections,K,D);result.corners.clear();double limit=std::max(params.minimum_corner_shift_limit_px,minimum_side*params.maximum_corner_shift_fraction);
        for(int i=0;i<4;i++){
            if(!std::isfinite(refined[i].x)||!std::isfinite(refined[i].y)){result.error="nonfinite_corner";return result;}
            result.maximum_shift_px=std::max(result.maximum_shift_px,cv::norm(refined[i]-raw[i]));result.corners.emplace_back(refined[i].x,refined[i].y);
        }
        if(result.maximum_shift_px>limit){result.error="corner_shift_exceeds_seed_gate";return result;}
        if(!cv::isContourConvex(result.corners)||cv::contourArea(result.corners,true)<=0){result.error="nonconvex_refined_quad";return result;}
        result.ok=true;
    }catch(const std::exception& e){result.error=e.what();}
    return result;
}
}
