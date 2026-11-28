# Nano Templated Vector Library

This simple vector/matrix library is designed to be header only with no dependencies.

**This was written with the goals of brevity and ease of use, there is no error checking, focus on utility.**
read the [docs](docs/overview.md), look at the [samples](samples/RTIOW/README.md), ignore the code. 

# Brevity > features.

The goal was to keep each header very short. None are over 200 lines, source directory is less than 100kb. Matrices are row-major; rotations are right-handed. Don't bother looking at the code, just rtfm, and look at the examples. The docs/samples/test are large, the actual src/ is tiny.

## Documentation

- [Project overview](docs/overview.md) — How to use this, why this was done the way it was done, and all documentation starts in the overview.

## Samples

![RTIOW final scene](samples/RTIOW/sample_thumb.jpg)

- [Ray Tracing in One Weekend (RTIOW)](samples/RTIOW/README.md) — final scene from the book, using `ntv::nvec3` for vectors, ~4 hours render time (unthreaded)

![RTIOW on CUDA](samples/CUDA/sample_thumb.jpg)

- [RTIOW on CUDA](samples/CUDA/README.md) — same final scene on the GPU, using `ntv::nvec3<float>` with `NTL_HD` ~4 seconds render time (RTX 4090)

## compiling

most applications will not need to compile anything here, as all code is in header files. Simply #include the header, and compile your project. 
`nvec2.h` / `nvec3.h` stand alone. `nmat3` needs `nvec2` / `nvec3` / `nquat`; `nmat4` needs `nvec3` / `nmat3`. Neither matrix header requires the other.
For `operator<<`, include `ntv_io.h` (`nvec2` / `nvec3` / `nmat3` / `nmat4` / `nquat`).
For CUDA, define the attribute macro before including, e.g. `#define NTL_HD __host__ __device__`. It defaults to empty.
`nmat3 * nvec2` is 2D affine (treats the vector as `(x,y,1)`, no w-divide), matching `nmat4 * nvec3`.

The repository includes a simple test app in `test/`, which can be compiled using cmake.

```
mkdir build
cd build
cmake ..
make
./testApp
```

Tests live in `test/test_nvec2.C`, `test_nvec3.C`, `test_nmat3.C`, `test_nmat4.C`, `test_nquat.C` (driven by `test/main.C`).

## origin

There are several small vector/matrix libraries to choose from. I have previously found the one presented on pages 534 to 557 of the book "Graphics Gems IV", Jean-François Doué to be a good example
([http://www.realtimerendering.com/resources/GraphicsGems/gems.html#gemsiv](http://www.realtimerendering.com/resources/GraphicsGems/gems.html#gemsiv))
([http://www.realtimerendering.com/resources/GraphicsGems/gemsiv/vec_mat/](http://www.realtimerendering.com/resources/GraphicsGems/gemsiv/vec_mat/))

This was very brief and useful, but I needed a version that was templated and had a determinant function, and I could not quickly find one, so I wrote this one.

I hope it is useful to you.