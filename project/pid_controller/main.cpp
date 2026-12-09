/**********************************************
 * Self-Driving Car Nano-degree - Udacity
 *  Created on: September 20, 2020
 *      Author: Munir Jojo-Verge
 				Aaron Brown
 **********************************************/

/**
 * @file main.cpp
 **/

#include <string>
#include <array>
#include <cfloat>
#include <cstdlib>
#include <chrono>
#include <cmath>
#include <iostream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <vector>
#include <iostream>
#include <fstream>
#include <typeinfo>

#include "json.hpp"
#include <carla/client/ActorBlueprint.h>
#include <carla/client/BlueprintLibrary.h>
#include <carla/client/Client.h>
#include <carla/client/Map.h>
#include <carla/client/Sensor.h>
#include <carla/client/TimeoutException.h>
#include <carla/client/World.h>
#include <carla/geom/Transform.h>
#include <carla/image/ImageIO.h>
#include <carla/image/ImageView.h>
#include <carla/sensor/data/Image.h>
#include "Eigen/QR"
#include "behavior_planner_FSM.h"
#include "motion_planner.h"
#include "planning_params.h"
#include "utils.h"
#include "pid_controller.h"
#include "control_utils.h"
#include <cstdlib>
#include <iomanip>

#include <limits>
#include <iostream>
#include <fstream>
#include <uWS/uWS.h>
#include <math.h>
#include <vector>
#include <cmath>

using namespace std;
using json = nlohmann::json;

#define _USE_MATH_DEFINES

string hasData(string s) {
  auto found_null = s.find("null");
    auto b1 = s.find_first_of("{");
    auto b2 = s.find_first_of("}");
    if (found_null != string::npos) {
      return "";
    }
    else if (b1 != string::npos && b2 != string::npos) {
      return s.substr(b1, b2 - b1 + 1);
    }
    return "";
}


template <typename T> int sgn(T val) {
    return (T(0) < val) - (val < T(0));
}

double angle_between_points(double x1, double y1, double x2, double y2){
  return atan2(y2-y1, x2-x1);
}

BehaviorPlannerFSM behavior_planner(
      P_LOOKAHEAD_TIME, P_LOOKAHEAD_MIN, P_LOOKAHEAD_MAX, P_SPEED_LIMIT,
      P_STOP_THRESHOLD_SPEED, P_REQ_STOPPED_TIME, P_REACTION_TIME,
      P_MAX_ACCEL, P_STOP_LINE_BUFFER);

// Decalre and initialized the Motion Planner and all its class requirements
MotionPlanner motion_planner(P_NUM_PATHS, P_GOAL_OFFSET, P_ERR_TOLERANCE);

bool have_obst = false;
vector<State> obstacles;

void path_planner(vector<double>& x_points, vector<double>& y_points, vector<double>& v_points, double yaw, double velocity, State goal, bool is_junction, string tl_state, vector< vector<double> >& spirals_x, vector< vector<double> >& spirals_y, vector< vector<double> >& spirals_v, vector<int>& best_spirals){

  State ego_state;

  ego_state.location.x = x_points[x_points.size()-1];
  ego_state.location.y = y_points[y_points.size()-1];
  ego_state.velocity.x = velocity;

  if( x_points.size() > 1 ){
  	ego_state.rotation.yaw = angle_between_points(x_points[x_points.size()-2], y_points[y_points.size()-2], x_points[x_points.size()-1], y_points[y_points.size()-1]);
  	ego_state.velocity.x = v_points[v_points.size()-1];
  	if(velocity < 0.01)
  		ego_state.rotation.yaw = yaw;

  }

  Maneuver behavior = behavior_planner.get_active_maneuver();

  goal = behavior_planner.state_transition(ego_state, goal, is_junction, tl_state);

  if(behavior == STOPPED){

  	int max_points = 20;
  	double point_x = x_points[x_points.size()-1];
  	double point_y = y_points[x_points.size()-1];
  	while( x_points.size() < max_points ){
  	  x_points.push_back(point_x);
  	  y_points.push_back(point_y);
  	  v_points.push_back(0);

  	}
  	return;
  }

  auto goal_set = motion_planner.generate_offset_goals(goal);

  auto spirals = motion_planner.generate_spirals(ego_state, goal_set);

  auto desired_speed = utils::magnitude(goal.velocity);

  State lead_car_state;  // = to the vehicle ahead...

  if(spirals.size() == 0){
  	cout << "Error: No spirals generated " << endl;
  	return;
  }

  for(int i = 0; i < spirals.size(); i++){

    auto trajectory = motion_planner._velocity_profile_generator.generate_trajectory( spirals[i], desired_speed, ego_state,
                                                                                    lead_car_state, behavior);

    vector<double> spiral_x;
    vector<double> spiral_y;
    vector<double> spiral_v;
    for(int j = 0; j < trajectory.size(); j++){
      double point_x = trajectory[j].path_point.x;
      double point_y = trajectory[j].path_point.y;
      double velocity = trajectory[j].v;
      spiral_x.push_back(point_x);
      spiral_y.push_back(point_y);
      spiral_v.push_back(velocity);
    }

    spirals_x.push_back(spiral_x);
    spirals_y.push_back(spiral_y);
    spirals_v.push_back(spiral_v);

  }

  best_spirals = motion_planner.get_best_spiral_idx(spirals, obstacles, goal);
  int best_spiral_idx = -1;

  if(best_spirals.size() > 0)
  	best_spiral_idx = best_spirals[best_spirals.size()-1];

  // Every candidate may be rejected (e.g. all collide). Keep the points we
  // already have instead of reading spirals_x[-1].
  if(best_spiral_idx < 0)
  	return;

  int index = 0;
  int max_points = 20;
  int add_points = spirals_x[best_spiral_idx].size();
  while( x_points.size() < max_points && index < add_points ){
    double point_x = spirals_x[best_spiral_idx][index];
    double point_y = spirals_y[best_spiral_idx][index];
    double velocity = spirals_v[best_spiral_idx][index];
    index++;
    x_points.push_back(point_x);
    y_points.push_back(point_y);
    v_points.push_back(velocity);
  }


}

void set_obst(vector<double> x_points, vector<double> y_points, vector<State>& obstacles, bool& obst_flag){

	for( int i = 0; i < x_points.size(); i++){
		State obstacle;
		obstacle.location.x = x_points[i];
		obstacle.location.y = y_points[i];
		obstacles.push_back(obstacle);
	}
	obst_flag = true;
}

// Read a tuning value from the environment so gains can be changed between runs
// without recompiling. Rejects anything that is not a finite number >= 0.
double env_or(const char* name, double fallback) {
  const char* text = std::getenv(name);
  if (text == nullptr || *text == '\0') return fallback;
  char* end = nullptr;
  const double value = std::strtod(text, &end);
  if (*end != '\0' || !std::isfinite(value) || value < 0.0) {
    cerr << "Ignoring invalid " << name << "='" << text << "', using " << fallback << endl;
    return fallback;
  }
  return value;
}

// Controller settings. The defaults were selected from fixed-length runs in CARLA
// (runs run02-run16, see ../REPORT.md section 4). They are the best of those
// experiments on one route and one 90 s run length, not a proven optimum.
struct Settings {
  double steer_kp = env_or("STEER_KP", 0.70);
  double steer_ki = env_or("STEER_KI", 0.002);
  double steer_kd = env_or("STEER_KD", 0.05);
  double speed_kp = env_or("SPEED_KP", 0.15);
  double speed_ki = env_or("SPEED_KI", 0.05);
  double speed_kd = env_or("SPEED_KD", 0.0);
  double lookahead = env_or("LOOKAHEAD", 3.0);  // m
};

// Below these speeds a zero-speed target means "hold the car still" (m/s).
const double kStopTargetSpeed = 0.05;
const double kStopActualSpeed = 0.20;
const double kHoldBrake = 0.5;

int main (int argc, char** argv)
{
  // --stationary reproduces project step 1: both PID objects exist, but the car
  // is held still with the brake. Use it for the stationary screenshot.
  bool stationary = false;
  for (int a = 1; a < argc; ++a) {
    if (string(argv[a]) == "--stationary") {
      stationary = true;
    } else {
      cerr << "Unknown option: " << argv[a] << " (only --stationary is supported)" << endl;
      return -1;
    }
  }

  cout << "starting server" << endl;
  uWS::Hub h;

  const Settings settings;
  int i = 0;

  // The log files are truncated once per run and then appended to.
  // Archive them (see ../run_experiment.sh) before starting the next run.
  ofstream file_steer("steer_pid_data.txt", ofstream::trunc);
  ofstream file_throttle("throttle_pid_data.txt", ofstream::trunc);
  ofstream file_telemetry("pid_telemetry.csv", ofstream::trunc);
  file_telemetry << "iteration,sim_time,dt,status,ref_speed,speed,speed_error,"
                    "speed_p,speed_i,speed_d,throttle,brake,desired_heading,yaw,"
                    "heading_error,steer_p,steer_i,steer_d,steer,cross_track_error,"
                    "x,y,target_x,target_y" << endl;

  ofstream file_config("pid_run_config.txt", ofstream::trunc);
  file_config << "stationary=" << stationary
              << "\nsteer_kp=" << settings.steer_kp
              << "\nsteer_ki=" << settings.steer_ki
              << "\nsteer_kd=" << settings.steer_kd
              << "\nspeed_kp=" << settings.speed_kp
              << "\nspeed_ki=" << settings.speed_ki
              << "\nspeed_kd=" << settings.speed_kd
              << "\nlookahead_m=" << settings.lookahead << endl;
  file_config.close();

  // Step 1: the two PID objects. Argument order: Kp, Ki, Kd, max, min.
  PID pid_steer = PID();
  PID pid_throttle = PID();
  pid_steer.Init(settings.steer_kp, settings.steer_ki, settings.steer_kd, 1.2, -1.2);
  pid_throttle.Init(settings.speed_kp, settings.speed_ki, settings.speed_kd, 1.0, -1.0);

  cout << "PID steer    Kp=" << settings.steer_kp << " Ki=" << settings.steer_ki
       << " Kd=" << settings.steer_kd << " limits [-1.2, 1.2]" << endl;
  cout << "PID throttle Kp=" << settings.speed_kp << " Ki=" << settings.speed_ki
       << " Kd=" << settings.speed_kd << " limits [-1, 1]" << endl;
  if (stationary) cout << "STATIONARY STAGE: the vehicle is held with the brake" << endl;

  // Previous simulation time stamp (s), used to compute delta time.
  bool have_prev_time = false;
  double prev_sim_time = 0.0;

  h.onMessage([&](uWS::WebSocket<uWS::SERVER> ws, char *data, size_t length, uWS::OpCode opCode)
  {
        // The network buffer is not null terminated: pass its length.
        auto s = hasData(string(data, length));

        // The client sends nothing new until it gets a reply, so every message
        // is answered. This is the reply used when the input cannot be trusted:
        // brake, no steering, and no new trajectory points.
        auto send_safe_stop = [&ws](const string& reason) {
          cerr << "Safe stop: " << reason << endl;
          json msgJson;
          msgJson["brake"] = 1.0;
          msgJson["throttle"] = 0.0;
          msgJson["steer"] = 0.0;
          for (const char* key : {"trajectory_x", "trajectory_y", "trajectory_v",
                                  "spirals_x", "spirals_y", "spirals_v", "spiral_idx"}) {
            msgJson[key] = json::array();
          }
          msgJson["active_maneuver"] = behavior_planner.get_active_maneuver();
          msgJson["update_point_thresh"] = 16;
          auto msg = msgJson.dump();
          ws.send(msg.data(), msg.length(), uWS::OpCode::TEXT);
        };

        if (s == "") {
          send_safe_stop("message has no usable JSON object");
          return;
        }

        vector<double> x_points, y_points, v_points, x_obst, y_obst;
        double yaw, vehicle_yaw, velocity, sim_time, waypoint_x, waypoint_y, waypoint_t;
        double x_position, y_position;
        bool is_junction;
        string tl_state;
        try {
          auto data = json::parse(s);

          x_points = data.at("traj_x").get<vector<double>>();
          y_points = data.at("traj_y").get<vector<double>>();
          v_points = data.at("traj_v").get<vector<double>>();
          // "yaw" is the heading of the planned path (what the planner expects).
          yaw = data.at("yaw");
          // "vehicle_yaw" is the car's real heading (rad), added to
          // simulatorAPI.py; steering feedback needs the measured value.
          vehicle_yaw = data.at("vehicle_yaw");
          velocity = data.at("velocity");
          sim_time = data.at("time");
          waypoint_x = data.at("waypoint_x");
          waypoint_y = data.at("waypoint_y");
          waypoint_t = data.at("waypoint_t");
          is_junction = data.at("waypoint_j");
          tl_state = data.at("tl_state").get<string>();
          x_position = data.at("location_x");
          y_position = data.at("location_y");

          if(!have_obst){
            x_obst = data.at("obst_x").get<vector<double>>();
            y_obst = data.at("obst_y").get<vector<double>>();
          }
        } catch (const std::exception& error) {
          send_safe_stop(error.what());
          return;
        }

        // A NaN or infinity in any scalar would reach the planner and the PID.
        if (!control::all_finite({yaw, vehicle_yaw, velocity, sim_time, waypoint_x,
                                  waypoint_y, waypoint_t, x_position, y_position})) {
          send_safe_stop("non-finite value in the telemetry");
          return;
        }

        // The planner indexes these arrays without checking them.
        if (!control::valid_trajectory(x_points, y_points, v_points)) {
          send_safe_stop("empty, mismatched or non-finite trajectory");
          return;
        }

        {
          if(!have_obst){
            set_obst(x_obst, y_obst, obstacles, have_obst);
          }

          State goal;
          goal.location.x = waypoint_x;
          goal.location.y = waypoint_y;
          goal.rotation.yaw = waypoint_t;

          vector< vector<double> > spirals_x;
          vector< vector<double> > spirals_y;
          vector< vector<double> > spirals_v;
          vector<int> best_spirals;

          path_planner(x_points, y_points, v_points, yaw, velocity, goal, is_junction, tl_state, spirals_x, spirals_y, spirals_v, best_spirals);

          // Delta time from the simulator's own clock, in seconds. (time() only
          // has 1 s resolution, so it returns 0 for most control cycles.)
          double new_delta_time = 0.0;  // first sample: no interval yet
          if (have_prev_time) {
            new_delta_time = sim_time - prev_sim_time;
            if (new_delta_time < 0.0) {
              cout << "Simulation time went backwards: resetting controllers" << endl;
              pid_steer.Reset();
              pid_throttle.Reset();
              new_delta_time = 0.0;
            }
          }
          have_prev_time = std::isfinite(sim_time);
          prev_sim_time = sim_time;

          // The planner only adds points, but check again before reading them.
          const bool trajectory_ok = control::valid_trajectory(x_points, y_points, v_points) &&
                                     std::isfinite(velocity) && velocity >= 0.0;

          ////////////////////////////////////////
          // Steering control
          ////////////////////////////////////////

          // Update the delta time with the previous command
          const double used_delta_time = pid_steer.UpdateDeltaTime(new_delta_time);

          // Steering error = HEADING error (rad): the direction from the car to a
          // point ahead on the planned path, minus the car's current heading.
          // Positive means the path is to the right, and CARLA's positive steer
          // turns right, so the PID output needs no sign flip. Note this is not a
          // wheel angle: the PID turns a heading error into a steer command.
          double error_steer = 0.0;
          double steer_output = 0.0;

          control::HeadingTarget target;
          if (trajectory_ok) {
            target = control::select_heading_target(x_points, y_points, x_position,
                                                    y_position, vehicle_yaw,
                                                    settings.lookahead);
          }

          if (target.valid) {
            // Wrapped to [-pi, pi] so crossing +/-180 deg is not a huge error.
            error_steer = control::wrap_angle(target.heading - vehicle_yaw);

            // Compute control to apply
            pid_steer.UpdateError(error_steer);
            steer_output = pid_steer.TotalError();
          } else {
            // No direction to follow (e.g. all points coincide while stopped).
            pid_steer.Reset();
          }

          ////////////////////////////////////////
          // Throttle control
          ////////////////////////////////////////

          // Update the delta time with the previous command
          pid_throttle.UpdateDeltaTime(new_delta_time);

          // Speed error (m/s) = desired - actual. The planner's desired speed is
          // the LAST element of v_points. Too slow gives a positive error and so
          // throttle; too fast gives a negative error and so brake.
          double error_throttle = 0.0;
          double desired_speed = 0.0;
          control::Pedals pedals = {0.0, 1.0};  // safe default: brake

          if (trajectory_ok) {
            desired_speed = std::max(v_points.back(), 0.0);
            error_throttle = desired_speed - velocity;

            if (desired_speed < kStopTargetSpeed && velocity < kStopActualSpeed) {
              // Stopped on purpose: hold the car and forget the old integral.
              pid_throttle.Reset();
              pedals = {0.0, kHoldBrake};
            } else {
              // Compute control to apply, then map [-1, 1] onto the two pedals.
              pid_throttle.UpdateError(error_throttle);
              pedals = control::map_longitudinal(pid_throttle.TotalError());
              // Never accelerate towards a zero target, even with integral left.
              if (desired_speed < kStopTargetSpeed) pedals.throttle = 0.0;
            }
          } else {
            pid_throttle.Reset();
          }

          double throttle_output = pedals.throttle;
          double brake_output = pedals.brake;

          if (stationary) {  // step 1 demonstration: override every actuator
            steer_output = 0.0;
            throttle_output = 0.0;
            brake_output = 1.0;
          }

          // Save data. Columns match plot_pid.py.
          file_steer << i << " " << error_steer << " " << steer_output << endl;
          file_throttle << i << " " << error_throttle << " " << brake_output
                        << " " << throttle_output << endl;

          // Extra signals for analysis: P, I and D are logged separately.
          const char* status = stationary ? "stationary"
                               : !trajectory_ok ? "invalid"
                               : !target.valid ? "no_heading" : "ok";
          const double nan = std::numeric_limits<double>::quiet_NaN();
          file_telemetry << std::setprecision(10) << i << ',' << sim_time << ','
              << used_delta_time << ',' << status << ',' << desired_speed << ','
              << velocity << ',' << error_throttle << ',' << pid_throttle.PTerm() << ','
              << pid_throttle.ITerm() << ',' << pid_throttle.DTerm() << ','
              << throttle_output << ',' << brake_output << ','
              << (target.valid ? target.heading : nan) << ',' << vehicle_yaw << ','
              << error_steer << ',' << pid_steer.PTerm() << ',' << pid_steer.ITerm() << ','
              << pid_steer.DTerm() << ',' << steer_output << ','
              << control::cross_track_error(x_points, y_points, x_position, y_position) << ','
              << x_position << ',' << y_position << ','
              << (target.valid ? target.x : nan) << ','
              << (target.valid ? target.y : nan) << endl;


          // Send control
          json msgJson;
          msgJson["brake"] = brake_output;
          msgJson["throttle"] = throttle_output;
          msgJson["steer"] = steer_output;

          msgJson["trajectory_x"] = x_points;
          msgJson["trajectory_y"] = y_points;
          msgJson["trajectory_v"] = v_points;
          msgJson["spirals_x"] = spirals_x;
          msgJson["spirals_y"] = spirals_y;
          msgJson["spirals_v"] = spirals_v;
          msgJson["spiral_idx"] = best_spirals;
          msgJson["active_maneuver"] = behavior_planner.get_active_maneuver();

          //  min point threshold before doing the update
          // for high update rate use 19 for slow update rate use 4
          msgJson["update_point_thresh"] = 16;

          auto msg = msgJson.dump();

          i = i + 1;

      ws.send(msg.data(), msg.length(), uWS::OpCode::TEXT);

    }

  });


  h.onConnection([&](uWS::WebSocket<uWS::SERVER> ws, uWS::HttpRequest req)
  {
      // A new client is an independent run: drop all controller history.
      pid_steer.Reset();
      pid_throttle.Reset();
      have_prev_time = false;
      cout << "Connected!!!" << endl;
    });


  h.onDisconnection([&h](uWS::WebSocket<uWS::SERVER> ws, int code, char *message, size_t length)
    {
      ws.close();
      cout << "Disconnected" << endl;
    });

  // Only the local simulator client talks to this server, so listen on the
  // loopback interface. CONTROLLER_BIND=0.0.0.0 restores the old behaviour for
  // a client on another machine; do that only on a trusted network.
  int port = 4567;
  const char* bind_env = std::getenv("CONTROLLER_BIND");
  const string bind_address = (bind_env && *bind_env) ? bind_env : "127.0.0.1";
  if (h.listen(bind_address.c_str(), port))
    {
      cout << "Listening to " << bind_address << ":" << port << endl;
      h.run();
    }
  else
    {
      cerr << "Failed to listen to port" << endl;
      return -1;
    }


}
