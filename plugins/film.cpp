// Film camera for Gazebo Classic: hands every rendered frame straight to ffmpeg and notes its simulated time.
// Sending the 6 MB pictures over ROS instead halved the simulation speed with eight robots.
#include <fcntl.h>
#include <csignal>
#include <cstdio>
#include <string>

#include <gazebo/gazebo.hh>
#include <gazebo/rendering/Camera.hh>
#include <gazebo/sensors/CameraSensor.hh>

namespace gazebo
{
class Film : public SensorPlugin
{
  sensors::CameraSensorPtr sensor;
  event::ConnectionPtr frame;
  FILE *video = nullptr, *times = nullptr;

public:
  void Load(sensors::SensorPtr s, sdf::ElementPtr sdf) override
  {
    sensor = std::dynamic_pointer_cast<sensors::CameraSensor>(s);
    const std::string dir = sdf->Get<std::string>("dir"), size = std::to_string(sensor->ImageWidth()) + "x" + std::to_string(sensor->ImageHeight()), fps = std::to_string(int(sensor->UpdateRate()));
    // written in fragments, so the film stays readable even if the simulator is killed
    signal(SIGPIPE, SIG_IGN);  // if ffmpeg fails, the film is lost but the robots drive on
    // own session and a finished piece every 2 s: if Gazebo hangs while closing and is killed, ffmpeg still sees the end of its input and completes the file
    video = popen(("exec setsid ffmpeg -y -loglevel error -f rawvideo -pix_fmt rgb24 -s " + size + " -r " + fps + " -i - -c:v h264_nvenc -preset p4 -cq 20 -b:v 0 -g 30 -pix_fmt yuv420p -movflags +frag_keyframe+empty_moov+default_base_moof '" + dir + "/uncut.mp4' 2> '" + dir + "/film_encoder.log'").c_str(), "w");
    times = fopen((dir + "/frames.csv").c_str(), "w");
    if (!video || !times) { gzerr << "film camera: cannot write to " << dir << "\n"; return; }
    fcntl(fileno(video), F_SETPIPE_SZ, 1 << 20);
    fprintf(times, "t\n");
    frame = sensor->Camera()->ConnectNewImageFrame([this](const unsigned char *image, unsigned int w, unsigned int h, unsigned int depth, const std::string &) {
      if (fwrite(image, depth, size_t(w) * h, video) != size_t(w) * h) return;
      fprintf(times, "%.3f\n", sensor->LastMeasurementTime().Double());
      fflush(times);
    });
    sensor->SetActive(true);
  }

  ~Film() override
  {
    frame.reset();
    if (video) pclose(video);
    if (times) fclose(times);
  }
};
GZ_REGISTER_SENSOR_PLUGIN(Film)
}  // namespace gazebo
