#pragma once

#include <ros/ros.h>
#include <ctime>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <iostream>
#include <visualization_msgs/Marker.h>
#include <algorithm>
#include <opencv2/opencv.hpp>
#include <geometry_msgs/PoseStamped.h>
#include <fstream>
#include <sensor_msgs/PointCloud2.h>
#include <Eigen/Dense>

using namespace std;
using namespace ros;
using namespace Eigen;
using namespace pcl;


namespace slam{
    struct Point{
        Point(){x = 0;y = 0;z = 0;};
        Point(double x, double y, double z) : x(x), y(y), z(z){};
        friend bool operator==(const Point& p, const Point& p2){
            return (p2.x == p.x && p2.y == p.y && p2.z == p.z);
        }
        bool operator!=(Point& p){
            return !(p==*this);
        }
        Point& operator=(const Point& p)
    {
        if(&p != this)            
        {
            x = p.x;
            y = p.y;
            z = p.z;
        }
        return *this;
    }
        bool operator!=(const Point& p) const {return !(*this == p);}
        double& operator[](int i) {
            if (i == 0) {return x;}
            else if (i == 1) {return y;}
            else{return z;} 
        }
        ostream& operator<<(ostream &os){
            os << x << ", " << y << ", " << z << endl;
            return os;
        }
        bool operator<(const Point& p) const {
            return (x < p.x && y < p.y && z < p.z);
        }
        Point operator()(Point a,Point b){
            for(int i=0; i < 3; i++)
            (*this)[i]=a[i+1]*b[i+2]-a[i+2]*b[i+1];
            return *this;}
        Point point_to_vector(Point a,Point b){
                for(int i=0; i < 3; i++)
                    (*this)[i]= b[i] - a[i];
                return *this;
            }
        double operator*(Point obj){
            double res=0;
            for(int i=0; i < 3; i++) res+=(*this)[i]*obj[i];
            return res;}

        double length(){
            return sqrt(pow(x,2) + pow(y,2)+pow(z,2));
        }
        bool in_size(Point min_size, Point max_size){
            return x >= min_size.x && x < max_size.x && y >= min_size.y && y < max_size.y && z >= min_size.z && z < max_size.z;
        }
        double x, y, z;
    };


    struct Particle{
        Point position;
        double weight;
        Particle(){};
        Particle(Point p, double w) : position(p), weight(w) {};
        bool operator<(const Particle& p) const {
            return (weight < p.weight);
        }
    };



    class BuilderMap{
        const static Point                                  local_map_size;
        const static int                                    local_voxel_size, \
                                                            width, height, range_max, need_point_in_cube;
        const static bool                                   is_point, is_save_map, is_upload_map, is_dynamic_map;
        const static double                                 fov;
        ros::NodeHandle                                     n;
        ros::Subscriber                                     range_sub;
        ros::Subscriber                                     local_pos_sub;
        ros::Publisher                                      map_pub;
        visualization_msgs::Marker                          marker_msgs;
        geometry_msgs::Quaternion                           q;
        pcl::PointCloud<pcl::PointXYZ>                      pointCloud;
        vector<vector<vector<unsigned short int>>>          local_median_map;
        vector<vector<vector<double>>>                      global_median_map;
    protected:
        const static int                                    global_voxel_size;
        ros::Publisher                                      marker_pub;
        const static Point                                  map_size;
        vector<vector<vector<int>>>                         global_map;
        geometry_msgs::PoseStamped                          local_pos;
    public:
        BuilderMap(){};
        BuilderMap(ros::NodeHandle n);
        ~BuilderMap();
        void                                    rosNodeInit();
        void                                    cameraRangeCallback(const sensor_msgs::PointCloud2 msg);
        void                                    local_posCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
        void                                    send_probability_map();
        void                                    voxels_on_vector(Point p, Point p2, vector<Point> &return_points);
        template <class T>
        vector<vector<vector<T>>>               create_map(const Point size);
        void                                    save_map(string filename, vector<vector<vector<int>>> map);
        void                                    upload_map(string filename, vector<vector<vector<int>>>& map, const Point & size);
    };



    class SLAM : public BuilderMap{
            const static int                    range_max, initial_number_of_particles, add_number_of_particles;
            const static Point                  saved_map_size, size_part_of_map;
            NodeHandle                          n;
            Publisher                           vizualisation_pub;
            vector<Particle>                    particle_weights;
            vector<vector<vector<int>>>         saved_map;
            vector<int>                         part_of_saved_map, part_of_global_map;
            vector<Point>                       free_pose_for_particle, particle_pose;
            visualization_msgs::Marker          marker;
            BuilderMap                          builder_map;
            void                                normalization_of_weights();
            double                              calculate_correlation_coefficient(vector<int> particle_map, vector<int> part_of_global_map);
            void                                get_part_of_map(const geometry_msgs::PoseStamped& position_in_global_map, const Point& position_in_saved_map, vector<int>& result_global_map, vector<int>& result_saved_map);

        public:
            SLAM(NodeHandle &node_handle);
            void                                show_particle();
            void                                initialization_weights();
            void                                add_few_particles(const int number_of_particles);
            void                                resampling_wheel();
            void                                initialization_particles_weight();
            void                                recalculation_of_weights();
            void                                update();
    };
};