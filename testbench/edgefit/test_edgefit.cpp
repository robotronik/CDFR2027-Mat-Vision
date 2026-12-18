#include "edge_fit.hpp"
#include <iostream>
#include <stdexcept>
double srgb(double x){return x<=.0031308?12.92*x:1.055*std::pow(x,1/2.4)-.055;}
int main(){try{
 cv::setNumThreads(1);cv::Mat K=(cv::Mat_<double>(3,3)<<200.,0.,128.,0.,200.,128.,0.,0.,1.);cv::Mat D=cv::Mat::zeros(1,5,CV_64F);int checks=0;
 for(double size:{18.,32.,80.})for(double angle:{0.,.23}){
  double c=std::cos(angle),s=std::sin(angle);std::vector<cv::Point2f> truth;for(auto p:std::vector<cv::Point2d>{{-size/2,-size/2},{size/2,-size/2},{size/2,size/2},{-size/2,size/2}})truth.emplace_back(126.35+c*p.x-s*p.y,119.7+s*p.x+c*p.y);
  cv::Mat image(256,256,CV_8UC3);double sigma=.8;
  for(int y=0;y<image.rows;y++)for(int x=0;x<image.cols;x++){
   cv::Point2d p(x,y);double coverage=1;
   for(int i=0;i<4;i++){cv::Point2d a(truth[i]),b(truth[(i+1)%4]);auto d=b-a;double distance=edgefit::cross(d,p-a)/cv::norm(d);coverage*=.5*(1+std::erf(distance/(sigma*std::sqrt(2.))));}
   double linear=.85-(.85-.02)*coverage;auto value=cv::saturate_cast<unsigned char>(srgb(linear)*255);image.at<cv::Vec3b>(y,x)={value,value,value};
  }
  auto coarse=truth;for(int i=0;i<4;i++){coarse[i].x+=i%2?.55:-.45;coarse[i].y+=i<2?.4:-.5;}auto original=coarse;edgefit::Sampler encoded(image,false),linear(image,true);
  auto a=edgefit::refine(encoded,encoded,coarse,K,D),b=edgefit::refine(linear,encoded,coarse,K,D);
  if(!a.ok||!b.ok)throw std::runtime_error("Synthetic edge failure "+a.error+" / "+b.error);
  double ea=0,eb=0;for(int i=0;i<4;i++){ea+=cv::norm(a.corners[i]-truth[i]);eb+=cv::norm(b.corners[i]-truth[i]);}
  ea/=4;eb/=4;std::cout<<"size "<<size<<" angle "<<angle<<" mean corner error encoded "<<ea<<" linear "<<eb<<'\n';
  if(eb>.3||eb>=ea)throw std::runtime_error("Linear-light synthetic recovery failed");if(coarse!=original)throw std::runtime_error("Input corners were modified");checks++;
 }
 // Nonzero lens distortion plus a spatial lighting gradient. All sample pixels
 // are rendered analytically from an ideal quad; no real-camera data is tuned.
 {
  cv::Mat k=(cv::Mat_<double>(3,3)<<140.,0.,160.,0.,140.,120.,0.,0.,1.);
  cv::Mat d=(cv::Mat_<double>(1,5)<<.18,.04,.001,-.002,0.);
  std::vector<cv::Point2d> ideal{{218.35,44.7},{254.2,51.25},{249.8,81.1},{212.5,73.4}};
  std::vector<cv::Point2d> pixel;for(int y=0;y<240;y++)for(int x=0;x<320;x++)pixel.emplace_back(x,y);
  auto undistorted=edgefit::undistort(pixel,k,d);cv::Mat image(240,320,CV_8UC3);
  for(size_t j=0;j<pixel.size();j++){
   double coverage=1.;for(int i=0;i<4;i++){auto direction=ideal[(i+1)%4]-ideal[i];double distance=edgefit::cross(direction,undistorted[j]-ideal[i])/cv::norm(direction);coverage*=.5*(1+std::erf(distance/(.8*std::sqrt(2.))));}
   double linear=(.83-.79*coverage)*(.9+.0004*pixel[j].x);auto v=cv::saturate_cast<unsigned char>(srgb(linear)*255);image.at<cv::Vec3b>(static_cast<int>(pixel[j].y),static_cast<int>(pixel[j].x))={v,v,v};
  }
  auto truth=edgefit::distort(ideal,k,d);edgefit::Quad coarse;for(int i=0;i<4;i++)coarse.emplace_back(truth[i].x+(i%2?.45:-.55),truth[i].y+(i<2?.4:-.5));
  edgefit::Sampler encoded(image,false),linear(image,true);auto result=edgefit::refine(linear,encoded,coarse,k,d);
  if(!result.ok)throw std::runtime_error("Distorted/gradient synthetic refinement failed: "+result.error);
  double error=0;for(int i=0;i<4;i++)error+=cv::norm(cv::Point2d(result.corners[i])-truth[i]);error/=4;
  std::cout<<"nonzero distortion and lighting gradient mean corner error "<<error<<'\n';if(error>.35)throw std::runtime_error("Distorted synthetic recovery exceeds tolerance");checks++;
 }
 cv::Mat flat(100,100,CV_8UC3,cv::Scalar(127,127,127));edgefit::Sampler sampler(flat,false);auto failed=edgefit::refine(sampler,sampler,{{20,20},{70,20},{70,70},{20,70}},K,D);if(failed.ok)throw std::runtime_error("Low contrast was accepted");checks++;
 auto invalid=edgefit::refine(sampler,sampler,{{20,20},{70,70},{70,20},{20,70}},K,D);if(invalid.ok)throw std::runtime_error("Crossed quad was accepted");checks++;
 std::cout<<"PASS "<<checks<<" edge-fit checks, OpenCV "<<CV_VERSION<<'\n';return 0;
}catch(std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
