#include "slam.hpp"
#include <matplotlibcpp.h>

using namespace slam;


//user parameter
const int    BuilderMap::local_voxel_size = 4;
const int    BuilderMap::global_voxel_size = 1;
const int    BuilderMap::need_point_in_cube = 1;
const int    BuilderMap::width = 640;
const int    BuilderMap::height = 480;
const int    BuilderMap::range_max = 12;
const bool   BuilderMap::is_point = false;
const bool   BuilderMap::is_save_map = false;
const bool   BuilderMap::is_upload_map = false;
const double BuilderMap::fov = 1.3962634;
const Point  BuilderMap::map_size(100, 100, 20);
const Point  BuilderMap::local_map_size(BuilderMap::local_voxel_size*2*BuilderMap::range_max, \
    BuilderMap::local_voxel_size*2*BuilderMap::range_max, BuilderMap::local_voxel_size*2*BuilderMap::range_max);

const int SLAM::range_max = 2;
const int SLAM::initial_number_of_particles = 1000;
const int SLAM::add_number_of_particles = 100;
const Point SLAM::saved_map_size(100, 100, 20);


SLAM::SLAM(ros::NodeHandle &node_handle) : BuilderMap(node_handle){
    srand(time(0));
    n = node_handle;
    saved_map = create_map<int>(saved_map_size);
    
    upload_map("map", saved_map, saved_map_size);
    //saved_map = {{{0, 0, 0, 0, 0, 0, 0, 0, 0},
    //              {1, 0, 0, 0, 0, 0, 1, 0, 0},
    //              {1, 1, 1, 0, 0, 0, 1, 1, 1},
    //              {1, 1, 1, 0, 0, 0, 1, 1, 1},
    //              {1, 0, 0, 0, 0, 0, 0, 0, 1},
    //              {0, 0, 0, 0, 0, 0, 0, 0, 0}}};
    //global_map = {{{0, 0, 0, 0},
    //               {1, 0, 0, 0},
    //               {1, 1, 1, 1}}};
    

    add_few_particles(initial_number_of_particles);
    initialization_weights();
}

void SLAM::rosInit(){
    vizualisation_pub = n.advertise<visualization_msgs::Marker>("/visualization_marker", 10);
}

void SLAM::update(){
    //cout << calculate_correlation_coefficient(particle_map, part_of_global_map) << endl;
    send_probability_map();
    //add_few_particles(add_number_of_particles/10);
    //recalculation_of_weights();
    //normalization_of_weights();
    //resampling_wheel();
    //normalization_of_weights();
    //show_particle();
    //matplotlibcpp::show();
    
    cout << "updated" << endl;
}

void SLAM::show_particle(){
    vector<int> x, y;
    for (int i = 0; i < particle_weights.size(); i++){
        x.push_back(particle_weights[i].position.x);
        y.push_back(particle_weights[i].position.y);
        matplotlibcpp::plot(x, y, "o");
        x.clear();y.clear();
    }
}

void SLAM::get_part_of_map(const geometry_msgs::PoseStamped& position_in_global_map, const Point& position_in_saved_map, vector<int>& result_global_map, vector<int>& result_saved_map){
    // range max 3 клетки
    result_global_map.clear();
    result_saved_map.clear();
    Point shift, shifted;
    shift.x = position_in_global_map.pose.position.x - position_in_saved_map.x + saved_map_size.x/2;
    shift.y = position_in_global_map.pose.position.y - position_in_saved_map.y + saved_map_size.y/2;
    shift.z = position_in_global_map.pose.position.z - position_in_saved_map.z + saved_map_size.z/2;
    // тут нужно указать максимальное значение цикла //
    for (int i = 0; i < map_size.z; i++){
        for (int j = 0; j < map_size.y; j++){
            for (int k = 0; k < map_size.x; k++){
                //saved_map + shift == global_map
                shifted.x = int(k-shift.x);
                shifted.y = int(j-shift.y);
                shifted.z = int(i-shift.z);
                if (shifted.z < saved_map_size.z && shifted.z >= 0 && shifted.y < saved_map_size.y && shifted.y >= 0 && shifted.x < saved_map_size.x && shifted.x >= 0 && global_map[i][j][k] != -1 && saved_map[shifted.z][shifted.y][shifted.x] != -1){
                    result_global_map.push_back(global_map[i][j][k]);
                    result_saved_map.push_back(saved_map[shifted.z][shifted.y][shifted.x]);
                }
            }
        }
    }
}

double SLAM::calculate_correlation_coefficient(vector<int> particle_map, vector<int> part_of_global_map){
    double A_ = 0;
    double B_ = 0;
    for (int i = 0; i < part_of_global_map.size(); i++){
        A_ += part_of_global_map[i];
        B_ += particle_map[i];
    }
    A_ /= part_of_global_map.size();
    B_ /= part_of_global_map.size();
    double part1 = 0;
    double part2 = 0;
    double part3 = 0;
    for (int i = 0; i < part_of_global_map.size(); i++){
        part1 += (part_of_global_map[i] - A_)*(particle_map[i] - B_);
        part2 += pow(part_of_global_map[i] - A_, 2);
        part3 += pow(particle_map[i] - B_, 2);
    }
    return part1/sqrt(part3*part2);
}


void SLAM::initialization_weights(){
    for (int i = 0; i < particle_weights.size(); i++){
        particle_weights[i].weight = 1.0/(particle_weights.size());
    }
}

void SLAM::add_few_particles(const int number_of_particles){
    Point p;

    //if (initial_number_of_particles > map_size.x*map_size.y*map_size.z){
    //    initial_number_of_particles = map_size.x*map_size.y*map_size.z*0.5;
    //}

    for (int i = 0; i < number_of_particles; i++){
        p.x = rand()%int(saved_map_size.x);
        p.y = rand()%int(saved_map_size.y);
        p.z = rand()%int(saved_map_size.z);
        //cout << p.x << " " << p.y << endl;
        get_part_of_map(local_pos, p, part_of_global_map, part_of_saved_map);
        //for (int j = 0; j < part_of_global_map.size(); j++){
        //    cout << part_of_global_map[j] << " ";
        //}
        //cout << endl;
        //for (int j = 0; j < part_of_saved_map.size(); j++){
        //    cout << part_of_saved_map[j] << " ";
        //}
        //cout << endl;
        double c = calculate_correlation_coefficient(part_of_global_map, part_of_saved_map);
        int pose = p.x + p.y*saved_map_size.x + p.z*saved_map_size.y*saved_map_size.x;
        if (c > 0 && find(particle_pose.begin(), particle_pose.end(), (pose)) == particle_pose.end()){
            particle_weights.push_back(Particle(p, pow(c, 2)));
            particle_pose.push_back(pose);
        }
    }
}

void SLAM::recalculation_of_weights(){
    for (int i = 0; i < particle_weights.size(); i++){
        
        get_part_of_map(local_pos, particle_weights[i].position, part_of_global_map, part_of_saved_map);
        particle_weights[i].weight *= calculate_correlation_coefficient(part_of_global_map, part_of_saved_map);
    }
}

void SLAM::normalization_of_weights(){
    for (int i = 0; i < particle_weights.size(); i++){
        particle_weights[i].weight = normalization_of_weight(i);
    }
}

double SLAM::normalization_of_weight(int index){
    double sum = 0;
    for (int i = 0; i < particle_weights.size(); i++){
        sum += particle_weights[i].weight;
    }
    return particle_weights[index].weight/sum;
}

void SLAM::resampling_wheel(){
    if (!particle_weights.size())return;
    vector<Particle> new_particle_list;
    vector<int>      new_pose_particle;
    int length = particle_weights.size();
    int index = (int)rand()%length;
    double beta = 0;
    double max_weight = -1;
    for (int i = 0; i < particle_weights.size(); i++){
        if (max_weight == -1 || max_weight < particle_weights[i].weight){
            max_weight = particle_weights[i].weight;
        }
    }
    for (int i = 0; i < length; i++){
        double f = (double)rand() / RAND_MAX;
        beta += f * 2*max_weight;
        while (beta > particle_weights[index].weight){
            beta -= particle_weights[index].weight;
            index = (index + 1)%length;
        }
        int pose = particle_weights[index].position.x + particle_weights[index].position.y*saved_map_size.x + particle_weights[index].position.z*saved_map_size.y*saved_map_size.x;
        if (find(new_pose_particle.begin(), new_pose_particle.end(), pose) == new_pose_particle.end()){
            new_pose_particle.push_back(pose);
            new_particle_list.push_back(particle_weights[index]);
        }
    }
    particle_weights = new_particle_list;
    particle_pose = new_pose_particle;
}










BuilderMap::BuilderMap(ros::NodeHandle node): n(node){
    rosNodeInit();

    local_median_map = create_map<short unsigned int>(local_map_size);
    global_median_map = create_map<double>(map_size);
    global_map = create_map<int>(map_size);

    if (is_upload_map){
        upload_map("map", global_map, map_size);
        for (int i = 0; i < map_size.z; i++){
            for (int j = 0; j < map_size.y; j++){
                for (int k = 0; k < map_size.x; k++){
                    global_median_map[i][j][k] = global_map[i][j][k];
                }
            }
        }
    }
    else{
        for (int i = 0; i < map_size.z; i++){
            for (int j = 0; j < map_size.y; j++){
                for (int k = 0; k < map_size.x; k++){
                    global_map[i][j][k] = -1;
                }
            }
        }
    }

    marker_msgs.action = visualization_msgs::Marker::ADD;
    marker_msgs.header.frame_id = "map";
    marker_msgs.pose.orientation.w = 0;
    marker_msgs.pose.orientation.x = 0;
    marker_msgs.pose.orientation.y = 0;
    marker_msgs.pose.orientation.z = 0;
    marker_msgs.color.a = 1.0f;
    marker_msgs.color.b = 1.0;
    
    marker_msgs.type = visualization_msgs::Marker::CUBE_LIST;
    marker_msgs.id = 1;
        
    marker_msgs.scale.x = 1.0/global_voxel_size;
    marker_msgs.scale.y = 1.0/global_voxel_size;
    marker_msgs.scale.z = 1.0/global_voxel_size;

    for (int i = 0; i < map_size.z; i++){
        for (int j = 0; j < map_size.y; j++) {
            for (int k = 0; k < map_size.x; k++) {
                global_median_map[i][j][k] = 50;
            }
        }
    }
}

BuilderMap::~BuilderMap(){
    if (is_save_map){
        cout << "Save map" << endl;
        save_map("map", global_map);
    }
}

void BuilderMap::rosNodeInit(){
    cout << "Startin build map" << endl;
    marker_pub = n.advertise<visualization_msgs::Marker>("/visualization_marker", 100);
    local_pos_sub = n.subscribe<geometry_msgs::PoseStamped>("/mavros/local_position/pose", 100, &BuilderMap::local_posCallback, this);
    range_sub = n.subscribe<sensor_msgs::PointCloud2>("/realsense_d435_depth/points", 100, &BuilderMap::cameraRangeCallback, this);
}

void BuilderMap::local_posCallback(const geometry_msgs::PoseStamped::ConstPtr& msg){
    local_pos = *msg;
    q = msg->pose.orientation;
}

void BuilderMap::cameraRangeCallback(const sensor_msgs::PointCloud2 msg){
    
    pcl::fromROSMsg(msg,pointCloud);
}

void BuilderMap::send_probability_map(){
    if(pointCloud.empty()){return;}

    // вычисляем углы
    // roll (x-axis rotation)
    double sinr_cosp = 2 * (q.w * q.x + q.y * q.z);
    double cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y);
    double yaw = std::atan2(sinr_cosp, cosr_cosp);

    // pitch (y-axis rotation)
    double sinp = std::sqrt(1 + 2 * (q.w * q.y - q.x * q.z));
    double cosp = std::sqrt(1 - 2 * (q.w * q.y - q.x * q.z));
    double roll = 2 * std::atan2(sinp, cosp) - M_PI / 2;

    // yaw (z-axis rotation)
    double siny_cosp = 2 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z);
    double pitch = std::atan2(siny_cosp, cosy_cosp);

    //строим матрицу поворота для нашего облака точек
    MatrixXd rotate_m(3, 3);
    rotate_m <<     cos(pitch)*cos(roll),       cos(pitch)*sin(roll)*sin(yaw)-sin(pitch)*cos(yaw),      cos(pitch)*sin(roll)*cos(yaw) +sin(pitch)*sin(yaw),
                    sin(pitch)*cos(roll),       sin(pitch)*sin(roll)*sin(yaw)+cos(pitch)*cos(yaw),      sin(pitch)*sin(roll)*cos(yaw)-cos(pitch)*sin(yaw),
                    -sin(roll),                 cos(roll)*sin(yaw),                                     cos(roll)*cos(yaw);

    // обнуляем карту точек
    cout << 1 << endl;
    for (int i = 0; i < local_map_size.z; i++){
        for (int j = 0; j < local_map_size.y; j++) {
            for (int k = 0; k < local_map_size.x; k++) {
                local_median_map[i][j][k] = 0;
            }
        }
    }
    cout << 2 << endl;
    // записываем каждую точку в её куб
    for (long int i = 0; i < width*height; i++){
        // отсеиваем точки по расстоянию до них (убираем дальние точки
        if (abs(pointCloud[i].z) < range_max && abs(-pointCloud[i].x) < range_max && abs(-pointCloud[i].y) < range_max){
            // прибавляем к кубу точку
            local_median_map[(int)((-pointCloud[i].y+range_max)*local_voxel_size)][(int)((-pointCloud[i].x+range_max)*local_voxel_size)][(int)((pointCloud[i].z+range_max)*local_voxel_size)] += 1;
        }
    }
    cout << 3 << endl;
    // перебираем полученную карту
    // вычисляя его глобальную позицию
    geometry_msgs::Point point;
    for (int i = 0; i < local_map_size.z; i++) {
        for (int j = 0; j < local_map_size.y; j++) {
            for (int k = 0; k < local_map_size.x; k++){
                // если в кубе больше X точек то
                if (local_median_map[i][j][k] <= need_point_in_cube){continue;}
                point.x = ((rotate_m(0,0)*(k - local_map_size.x/2 + (1/local_voxel_size)/2) + rotate_m(0,1)*(j - local_map_size.y/2 + (1/local_voxel_size)/2) + rotate_m(0,2)*(i - local_map_size.z/2 + (1/local_voxel_size)/2))   / local_voxel_size + local_pos.pose.position.x)*global_voxel_size;
                point.y = ((rotate_m(1,0)*(k - local_map_size.x/2 + (1/local_voxel_size)/2) + rotate_m(1,1)*(j - local_map_size.y/2 + (1/local_voxel_size)/2) + rotate_m(1,2)*(i - local_map_size.z/2 + (1/local_voxel_size)/2))   / local_voxel_size + local_pos.pose.position.y)*global_voxel_size;
                point.z = ((rotate_m(2,0)*(k - local_map_size.x/2 + (1/local_voxel_size)/2) + rotate_m(2,1)*(j - local_map_size.y/2 + (1/local_voxel_size)/2) + rotate_m(2,2)*(i - local_map_size.z/2 + (1/local_voxel_size)/2))   / local_voxel_size + local_pos.pose.position.z)*global_voxel_size;
                // смотрим что куб влезает в карту глобальную
                if (abs(round(point.x)) >= map_size.x/2 or abs(round(point.y)) >= map_size.y/2 or abs(round(point.z)) >= map_size.z/2){continue;}
                point.x += map_size.x/2;point.y += map_size.y/2;point.z += map_size.z/2;
                // записываем данные в глобальную медианую карту
                vector<Point> voxels;
                Point c, ab, am;
                Point a(local_pos.pose.position.x * global_voxel_size+map_size.x/2, local_pos.pose.position.y * global_voxel_size+map_size.y/2, local_pos.pose.position.z * global_voxel_size+map_size.z/2);
                Point b(point.x + (1.0/global_voxel_size)/2, point.y + (1.0/global_voxel_size)/2, point.z + (1.0/global_voxel_size)/2);
                voxels_on_vector(a, b, voxels);
                for (int f = 0; f < voxels.size(); f++){
                    if (int(voxels[f].x) >= map_size.x || int(voxels[f].y) >= map_size.y || int(voxels[f].z) >= map_size.z){continue;}
                    if (!global_median_map[int(voxels[f].z)][int(voxels[f].y)][int(voxels[f].x)])continue;
                    Point m(voxels[f][0]+(1.0/global_voxel_size)/2, voxels[f][1]+(1.0/global_voxel_size)/2, voxels[f][2]+(1.0/global_voxel_size)/2);
                    ab.point_to_vector(a, b);
                    am.point_to_vector(a, m);
                    c(ab, am);
                    double r = c.length()/ab.length();
                    if (!r){r = 1;}
                    global_median_map[int(voxels[f].z)][int(voxels[f].y)][int(voxels[f].x)] -= pow(r, -1)/10000;
                    geometry_msgs::Point temp;
                    temp.y = (voxels[f].y - map_size.y/2)*(1.0/global_voxel_size);
                    temp.x = (voxels[f].x - map_size.x/2)*(1.0/global_voxel_size);
                    temp.z = (voxels[f].z - map_size.z/2)*(1.0/global_voxel_size);
                    if (global_median_map[int(voxels[f].z)][int(voxels[f].y)][int(voxels[f].x)] < 20){
                        global_map[point.z][point.y][point.x] = 0;
                        if (find(marker_msgs.points.begin(), marker_msgs.points.end(), temp) != marker_msgs.points.end()){
                            marker_msgs.points.erase(find(marker_msgs.points.begin(), marker_msgs.points.end(), temp));
                        }
                    }
                    if (global_median_map[int(voxels[f].z)][int(voxels[f].y)][int(voxels[f].x)] < 0){
                        global_median_map[int(voxels[f].z)][int(voxels[f].y)][int(voxels[f].x)] = 0;
                    }
                }
                if (abs(i/local_voxel_size-range_max) >= (range_max-2) || abs(j/local_voxel_size-range_max) >= (range_max-2) || abs(k/local_voxel_size-range_max) >= (range_max-2)){continue;}
                int x = round(point.x), y = round(point.y), z = round(point.z);
                if (global_median_map[z][y][x] == 100){continue;}
                global_median_map[z][y][x] += 5; 
                point.y = (y - map_size.y/2)*(1.0/global_voxel_size);
                point.x = (x - map_size.x/2)*(1.0/global_voxel_size);
                point.z = (z - map_size.z/2)*(1.0/global_voxel_size);
                if (global_median_map[z][y][x] > 80 \
                    && find(marker_msgs.points.begin(), marker_msgs.points.end(), point) == marker_msgs.points.end()){
                    global_map[z][y][x] = 1;
                    marker_msgs.points.push_back(point);
                }
                if (global_median_map[z][y][x] > 100){
                    global_median_map[z][y][x] = 100;
                }
                        
            }
        }
    }
    cout << 5 << endl;
    marker_pub.publish(marker_msgs);
    // сохраняем карт

}

void BuilderMap::voxels_on_vector(const Point & main_point, const Point & point, vector<Point> &return_points){
    double r = sqrt(pow(main_point.x-point.x, 2) + pow(main_point.y-point.y, 2) + pow(main_point.z-point.z, 2));
    Point p, p_last;
    for (double i = 0; i <= r+0.3;i+=0.1){
        p.x = round((i * (point.x-main_point.x))/r + main_point.x);
        p.y = round((i * (point.y-main_point.y))/r + main_point.y);
        p.z = round((i * (point.z-main_point.z))/r + main_point.z);
        if (p == p_last)continue;
        return_points.push_back(p);
        p_last = p;
    }
}

void BuilderMap::save_map(string filename, vector<vector<vector<int>>> map){
    string path = "../maps/" + filename + ".txt";
    ofstream file(path);
    cout << "Saving map " << path << endl;
    if (!file.is_open()){cout << "Файл не может быть открыт!\n";}
    if (!map.size()){cout << "Map is empty";return;}
    file << map[0][0].size() << " " << map[0].size() << " " << map.size();
    for (int i = 0; i < map.size(); i++) {
        for (int j = 0; j < map[0].size(); j++) {
            for (int k = 0; k < map[0][0].size(); k++) {
                file << " " << (map[i][j][k] == -1 ? 2: map[i][j][k]);
            }
        }
    }
    cout << "Saving is complete" << endl;
    file.close();
}

void BuilderMap::upload_map(string filename, vector<vector<vector<int>>> map, const Point &max_size){
    string path = "../maps/" + filename + ".txt";
    fstream file(path);
    cout << "Uploading map " << endl;
    Point shift, size;
    file >> size.x >> size.y >> size.z;
    shift.x = int((max_size.x-size.x)/2);
    shift.y = int((max_size.y-size.y)/2);
    shift.z = int((max_size.z-size.z)/2);
    if (!(size < max_size)){
        cout << "Uploading map size > our map size!";
        size = max_size;
    }

    for (int i = 0; i < size.z; i++) {
        for (int j = 0; j < size.y; j++) {
            for (int k = 0; k < size.x; k++) {
                file >> map[i][j][k];
                map[i][j][k] = (map[i][j][k] == 2 ? -1: map[i][j][k]);
            }
        }
    }
    file.close();
    cout << "Uploading map is complete" << endl;
}

void show_map(vector<vector<vector<int>>> map){
    for (int i = 0; i < map.size(); i++){
        for (int j = 0; j < map[0].size(); j++){
            for (int k = 0; k < map[0][0].size(); k++){
                cout << map[i][j][k] << " ";
            }
        cout << endl;
        }
    }
}

template <class T>
vector<vector<vector<T>>> BuilderMap::create_map(const Point size){
    vector<vector<vector<T>>> map(size.z, vector<vector<T>>(size.y, vector<T>(size.x, 0)));
    return map;
}
