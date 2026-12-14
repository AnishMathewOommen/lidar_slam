/* pcl_config.h for the single-threaded WebAssembly build of the backend
   (web/build_wasm_backend.sh), which compiles PCL 1.14.0's headers from source: no precompiled
   point types (every template is instantiated from the headers), no optional drivers. */
#if (!defined(_MSC_VER) && __cplusplus < 201402L) || (defined(_MSC_VER) && _MSC_VER < 1900)
  #error PCL requires C++14 or above
#endif

#define BUILD_Release
#define PCL_MAJOR_VERSION 1
#define PCL_MINOR_VERSION 14
#define PCL_REVISION_VERSION 0
#define PCL_DEV_VERSION 0
#define PCL_VERSION_PRETTY "1.14.0"
#define PCL_VERSION_CALC(MAJ, MIN, PATCH) (MAJ*100000+MIN*100+PATCH)
#define PCL_VERSION \
    PCL_VERSION_CALC(PCL_MAJOR_VERSION, PCL_MINOR_VERSION, PCL_REVISION_VERSION)
#define PCL_VERSION_COMPARE(OP, MAJ, MIN, PATCH) \
    (PCL_VERSION*10+PCL_DEV_VERSION OP PCL_VERSION_CALC(MAJ, MIN, PATCH)*10)

#define PCL_INDEX_SIGNED true
#define PCL_INDEX_SIZE 32

#define HAVE_POSIX_MEMALIGN
#define PCL_NO_PRECOMPILE
#define VERBOSITY_LEVEL_WARN
