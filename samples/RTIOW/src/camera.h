#ifndef CAMERA_H
#define CAMERA_H

#include "hittable.h"
#include "material.h"

class camera {
  public:
    double aspect_ratio = 1.0;  // Ratio of image width over height
    int    image_width  = 100;  // Rendered image width in pixel count
    int    samples_per_pixel = 10;   // Count of random samples for each pixel
    int    max_depth         = 10;   // Maximum number of ray bounces into scene
    double vfov = 90; // Vertical field of view in degrees
    point3d lookfrom = point3d(0, 0, 0);
    point3d lookat = point3d(0, 0, -1);
    nvec3d vup = nvec3d(0, 1, 0);
    double defocus_angle = 0;
    double focus_dist = 10;
    size_t progressCount = 10;

    void render(const hittable& world) {
        initialize();

        size_t pixelCount = image_height * image_width;
        float* image = new float[3 * pixelCount];
        size_t next = 1;
        for (size_t y = 0; y < image_height; y++) {
            for (size_t x = 0; x < image_width; x++) {
                color pixel_color(0, 0, 0);
                for (int sample = 0; sample < samples_per_pixel; sample++) {
                    ray r = get_ray(x, y);
                    pixel_color += ray_color(r, max_depth, world);
                }
                write_color(image, image_width, x, y, pixel_samples_scale * pixel_color);
            }
            while ((y + 1) * progressCount >= next * image_height) {
                std::cout << "rendering ... " << (next * 100 / progressCount) << "%" << std::endl;
                ++next;
            }
        }
        std::cout << "Rendering finished" << std::endl;
        Exr("./build/test.exr", image_width, image_height, image);
        delete[] image;
    }

  private:
    int      image_height;         // Rendered image height
    double   pixel_samples_scale;  // Color scale factor for a sum of pixel samples
    point3d  center;               // Camera center
    point3d  pixel00_loc;          // Location of pixel 0, 0
    nvec3d   pixel_delta_u;        // Offset to pixel to the right
    nvec3d   pixel_delta_v;        // Offset to pixel below
    nvec3d   u, v, w;
    nvec3d   defocus_disk_u;
    nvec3d   defocus_disk_v;

    void initialize() {
        image_height = int(image_width / aspect_ratio);
        image_height = (image_height < 1) ? 1 : image_height;

        pixel_samples_scale = 1.0 / samples_per_pixel;

        center = lookfrom;

        // Determine viewport dimensions.
        //auto focal_length = (center - lookat).length();
        auto theta = degrees_to_radians(vfov);
        auto h = std::tan(theta / 2);
        auto viewport_height = 2.0 * h * focus_dist;
        auto viewport_width = viewport_height * (double(image_width) / image_height);

        // calculate the u, v, w vectors
        w = (lookfrom - lookat).normalized();
        u = vup.cross(w).normalized();
        v = w.cross(u);

        // Calculate the vectors across the horizontal and down the vertical viewport edges.
        auto viewport_u = viewport_width * u;
        auto viewport_v = viewport_height * -v;

        // Calculate the horizontal and vertical delta vectors from pixel to pixel.
        pixel_delta_u = viewport_u / image_width;
        pixel_delta_v = viewport_v / image_height;

        // Calculate the location of the upper left pixel.
        auto viewport_upper_left = center - (focus_dist * w) - viewport_u / 2 - viewport_v / 2;
        pixel00_loc = viewport_upper_left + 0.5 * (pixel_delta_u + pixel_delta_v);

        // Calculate the defocus disk basis vectors.
        auto defocus_radius = focus_dist * std::tan(degrees_to_radians(defocus_angle / 2));
        defocus_disk_u = u * defocus_radius;
        defocus_disk_v = v * defocus_radius;
    }

    ray get_ray(int i, int j) const {
        // Construct a camera ray originating from the defocus disk and directed at a randomly
        // sampled point around the pixel location i, j.

        auto offset = sample_square();
        auto pixel_sample = pixel00_loc
                          + ((i + offset[0]) * pixel_delta_u)
                          + ((j + offset[1]) * pixel_delta_v);

        auto ray_origin = (defocus_angle <= 0) ? center : defocus_disk_sample();
        auto ray_direction = pixel_sample - ray_origin;

        return ray(ray_origin, ray_direction);
    }

    nvec3d sample_square() const {
        // Returns the vector to a random point in the [-.5,-.5]-[+.5,+.5] unit square.
        return nvec3d(random_double() - 0.5, random_double() - 0.5, 0);
    }

    nvec3d defocus_disk_sample() const {
        // Returns a random point on the defocus disk.
        auto p = random_in_unit_disk();
        return center + (defocus_disk_u * p[0]) + (defocus_disk_v * p[1]);
    }

    color ray_color(const ray& r, int depth, const hittable& world) const {
        // If we've exceeded the ray bounce limit, no more light is gathered.
        if (depth <= 0)
            return color(0, 0, 0);
        hit_record rec;

        if (world.hit(r, interval(0.001, infinity), rec)) {
            ray scattered;
            color attenuation;
            if (rec.mat->scatter(r, rec, attenuation, scattered))
                return attenuation * ray_color(scattered, depth - 1, world);
            return color(0, 0, 0);
        }

        nvec3d unit_direction = (r.direction()).normalized();
        auto a = 0.5 * (unit_direction[1] + 1.0);
        return (1.0 - a) * color(1.0, 1.0, 1.0) + a * color(0.5, 0.7, 1.0);
    }
};

#endif
