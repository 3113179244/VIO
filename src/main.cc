/**
 * TUM-VI Monocular-Inertial runner.
 *
 * Command:
 * ./bin/VIO \
 *   Vocabulary/ORBvoc.txt \
 *   config/TUM-VI.yaml \
 *   TUM/dataset-room1_512_16/mav0/cam0/data \
 *   TUM/dataset-room1_512_16/mav0/cam0/data.csv \
 *   TUM/dataset-room1_512_16/mav0/imu0/data.csv
 */

#include <algorithm>
#include <chrono>
#include <cctype>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "System.h"
#include "ImuTypes.h"

using namespace std;

namespace
{

string Trim(const string &input)
{
    const size_t first = input.find_first_not_of(" \t\r\n\"");
    if (first == string::npos)
        return "";

    const size_t last = input.find_last_not_of(" \t\r\n\"");
    return input.substr(first, last - first + 1);
}

// Supports both comma-separated CSV rows and whitespace-separated rows.
vector<string> SplitRow(const string &line)
{
    vector<string> fields;

    if (line.find(',') != string::npos)
    {
        string field;
        stringstream stream(line);
        while (getline(stream, field, ','))
            fields.push_back(Trim(field));
    }
    else
    {
        string field;
        stringstream stream(line);
        while (stream >> field)
            fields.push_back(Trim(field));
    }

    return fields;
}

bool IsCommentOrEmpty(const string &line)
{
    const string trimmed = Trim(line);
    return trimmed.empty() || trimmed[0] == '#';
}

void LoadImagesTUMVI(const string &image_dir,
                     const string &camera_csv,
                     vector<string> &image_files,
                     vector<double> &camera_timestamps)
{
    ifstream file(camera_csv);
    if (!file.is_open())
        throw runtime_error("Cannot open camera CSV: " + camera_csv);

    string line;
    while (getline(file, line))
    {
        if (IsCommentOrEmpty(line))
            continue;

        const vector<string> fields = SplitRow(line);
        if (fields.empty())
            continue;

        try
        {
            // TUM-VI timestamps are stored in nanoseconds.
            const double timestamp_ns = stod(fields[0]);
            camera_timestamps.push_back(timestamp_ns * 1e-9);

            // If the CSV contains a filename column, use it. Otherwise use
            // <timestamp>.png, which is the common TUM-VI image naming scheme.
            string filename;
            if (fields.size() >= 2 && !fields[1].empty())
                filename = fields[1];
            else
                filename = fields[0] + ".png";

            if (filename.find(".png") == string::npos &&
                filename.find(".jpg") == string::npos &&
                filename.find(".jpeg") == string::npos)
            {
                filename += ".png";
            }

            // The filename in data.csv is normally relative to cam0/data.
            // Keep absolute paths unchanged.
            if (!filename.empty() && filename[0] == '/')
                image_files.push_back(filename);
            else
                image_files.push_back(image_dir + "/" + filename);
        }
        catch (const exception &)
        {
            // Ignore non-data rows, such as a CSV header.
            continue;
        }
    }

    if (image_files.empty() || image_files.size() != camera_timestamps.size())
        throw runtime_error("No valid camera data found in: " + camera_csv);
}

void LoadIMU(const string &imu_csv,
             vector<double> &imu_timestamps,
             vector<cv::Point3f> &accelerations,
             vector<cv::Point3f> &gyroscopes)
{
    ifstream file(imu_csv);
    if (!file.is_open())
        throw runtime_error("Cannot open IMU CSV: " + imu_csv);

    string line;
    while (getline(file, line))
    {
        if (IsCommentOrEmpty(line))
            continue;

        const vector<string> fields = SplitRow(line);
        if (fields.size() < 7)
            continue;

        try
        {
            // TUM-VI IMU column order:
            // timestamp, gyro_x, gyro_y, gyro_z, acc_x, acc_y, acc_z.
            const double timestamp_ns = stod(fields[0]);
            const float gyro_x = static_cast<float>(stod(fields[1]));
            const float gyro_y = static_cast<float>(stod(fields[2]));
            const float gyro_z = static_cast<float>(stod(fields[3]));
            const float acc_x = static_cast<float>(stod(fields[4]));
            const float acc_y = static_cast<float>(stod(fields[5]));
            const float acc_z = static_cast<float>(stod(fields[6]));

            imu_timestamps.push_back(timestamp_ns * 1e-9);
            gyroscopes.emplace_back(gyro_x, gyro_y, gyro_z);
            accelerations.emplace_back(acc_x, acc_y, acc_z);
        }
        catch (const exception &)
        {
            // Ignore non-data rows, such as a CSV header.
            continue;
        }
    }

    if (imu_timestamps.empty() ||
        imu_timestamps.size() != accelerations.size() ||
        imu_timestamps.size() != gyroscopes.size())
    {
        throw runtime_error("No valid IMU data found in: " + imu_csv);
    }
}

} // namespace

int main(int argc, char **argv)
{
    // This executable accepts exactly one TUM-VI sequence:
    // argv[1] vocabulary
    // argv[2] camera/IMU settings
    // argv[3] image directory
    // argv[4] camera timestamp CSV
    // argv[5] IMU CSV
    if (argc != 6)
    {
        cerr << "\nUsage: " << argv[0]
             << " path_to_vocabulary"
             << " path_to_settings"
             << " path_to_image_folder"
             << " path_to_camera_data.csv"
             << " path_to_imu_data.csv"
             << endl;
        return 1;
    }

    const string vocabulary_path = argv[1];
    const string settings_path = argv[2];
    const string image_dir = argv[3];
    const string camera_csv = argv[4];
    const string imu_csv = argv[5];

    vector<string> image_files;
    vector<double> camera_timestamps;
    vector<double> imu_timestamps;
    vector<cv::Point3f> accelerations;
    vector<cv::Point3f> gyroscopes;

    try
    {
        cout << "Loading TUM-VI camera data..." << endl;
        LoadImagesTUMVI(image_dir, camera_csv, image_files, camera_timestamps);

        cout << "Loading TUM-VI IMU data..." << endl;
        LoadIMU(imu_csv, imu_timestamps, accelerations, gyroscopes);
    }
    catch (const exception &e)
    {
        cerr << "Dataset loading failed: " << e.what() << endl;
        return 1;
    }

    cout << "Camera frames: " << image_files.size() << endl;
    cout << "IMU measurements: " << imu_timestamps.size() << endl;

    // Find the last IMU sample at or before the first camera timestamp.
    // If IMU starts after the first image, start from the first IMU sample.
    size_t imu_index = 0;
    while (imu_index + 1 < imu_timestamps.size() &&
           imu_timestamps[imu_index + 1] <= camera_timestamps.front())
    {
        ++imu_index;
    }

    // Keep the ORB-SLAM3-style System interface for now. When your own VIO
    // System API is ready, this is the main construction/call site to replace.
    System SLAM(
        vocabulary_path,
        settings_path,
        System::IMU_MONOCULAR,
        true);

    const float image_scale = SLAM.GetImageScale();
    cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8, 8));
    vector<double> tracking_times;
    tracking_times.reserve(image_files.size());

    for (size_t image_index = 0; image_index < image_files.size(); ++image_index)
    {
        cv::Mat image = cv::imread(image_files[image_index], cv::IMREAD_GRAYSCALE);
        if (image.empty())
        {
            cerr << "Failed to load image: " << image_files[image_index] << endl;
            SLAM.Shutdown();
            return 1;
        }

        clahe->apply(image, image);

        const double frame_timestamp = camera_timestamps[image_index];

        // Collect all IMU measurements up to the current camera timestamp.
        vector<IMU::Point> imu_measurements;
        if (image_index > 0)
        {
            while (imu_index < imu_timestamps.size() &&
                   imu_timestamps[imu_index] <= frame_timestamp)
            {
                imu_measurements.emplace_back(
                    accelerations[imu_index].x,
                    accelerations[imu_index].y,
                    accelerations[imu_index].z,
                    gyroscopes[imu_index].x,
                    gyroscopes[imu_index].y,
                    gyroscopes[imu_index].z,
                    imu_timestamps[imu_index]);
                ++imu_index;
            }
        }

        if (image_scale != 1.0f)
        {
            const int width = static_cast<int>(image.cols * image_scale);
            const int height = static_cast<int>(image.rows * image_scale);
            cv::resize(image, image, cv::Size(width, height));
        }

        const auto start = chrono::steady_clock::now();

        // Monocular + IMU tracking.
        SLAM.TrackMonocular(image, frame_timestamp, imu_measurements);

        const auto finish = chrono::steady_clock::now();
        const double tracking_time =
            chrono::duration_cast<chrono::duration<double>>(finish - start).count();
        tracking_times.push_back(tracking_time);

        // Keep the playback rate close to the dataset rate.
        if (image_index + 1 < camera_timestamps.size())
        {
            const double frame_interval =
                camera_timestamps[image_index + 1] - frame_timestamp;
            if (tracking_time < frame_interval)
            {
                this_thread::sleep_for(
                    chrono::duration<double>(frame_interval - tracking_time));
            }
        }

        if (image_index % 100 == 0)
        {
            cout << "Processed " << image_index + 1 << "/"
                 << image_files.size() << " frames" << endl;
        }
    }

    SLAM.Shutdown();

    // Save trajectories using the current System interface.
    SLAM.SaveTrajectoryEuRoC("CameraTrajectory.txt");
    SLAM.SaveKeyFrameTrajectoryEuRoC("KeyFrameTrajectory.txt");

    if (!tracking_times.empty())
    {
        vector<double> sorted_times = tracking_times;
        sort(sorted_times.begin(), sorted_times.end());

        double total_time = 0.0;
        for (const double time : tracking_times)
            total_time += time;

        cout << "-------" << endl;
        cout << "Median tracking time: "
             << sorted_times[sorted_times.size() / 2] << " s" << endl;
        cout << "Mean tracking time: "
             << total_time / tracking_times.size() << " s" << endl;
    }

    return 0;
}
