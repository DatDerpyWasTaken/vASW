// The parts of X-Plane's plugin interface that this plugin uses, written out from
// https://developer.x-plane.com/sdk/ so it builds without the SDK download.
#pragma once

#define XPLM_API extern "C" __declspec(dllimport)
#define PLUGIN_API extern "C" __declspec(dllexport)

typedef int XPLMPluginID;
typedef void* XPLMDataRef;
typedef void* XPLMObjectRef;
typedef void* XPLMInstanceRef;
typedef void* XPLMProbeRef;
typedef void* XPLMFlightLoopID;

enum { xplm_ProbeY = 0 };
enum { xplm_ProbeHitTerrain = 0, xplm_ProbeError = 1, xplm_ProbeMissed = 2 };
enum { xplm_FlightLoop_Phase_BeforeFlightModel = 0, xplm_FlightLoop_Phase_AfterFlightModel = 1 };

typedef struct {
    int structSize;
    float locationX, locationY, locationZ;
    float normalX, normalY, normalZ;
    float velocityX, velocityY, velocityZ;
    int is_wet;
} XPLMProbeInfo_t;

typedef struct {
    int structSize;
    float x, y, z;
    float pitch, heading, roll;
} XPLMDrawInfo_t;

typedef float (*XPLMFlightLoop_f)(float sinceLastCall, float sinceLastFlightLoop, int counter, void* refcon);
typedef struct {
    int structSize;
    int phase;
    XPLMFlightLoop_f callbackFunc;
    void* refcon;
} XPLMCreateFlightLoop_t;
typedef void (*XPLMObjectLoaded_f)(XPLMObjectRef object, void* refcon);

XPLM_API void XPLMDebugString(const char* text);
XPLM_API void XPLMGetSystemPath(char* path);
XPLM_API void XPLMEnableFeature(const char* feature, int enable);

XPLM_API XPLMDataRef XPLMFindDataRef(const char* name);
XPLM_API double XPLMGetDatad(XPLMDataRef ref);
XPLM_API float XPLMGetDataf(XPLMDataRef ref);
XPLM_API int XPLMGetDatai(XPLMDataRef ref);
XPLM_API void XPLMSetDatad(XPLMDataRef ref, double value);
XPLM_API void XPLMSetDataf(XPLMDataRef ref, float value);
XPLM_API void XPLMSetDatavf(XPLMDataRef ref, float* values, int offset, int count);

XPLM_API void XPLMWorldToLocal(double lat, double lon, double alt, double* x, double* y, double* z);
XPLM_API void XPLMLocalToWorld(double x, double y, double z, double* lat, double* lon, double* alt);

XPLM_API XPLMProbeRef XPLMCreateProbe(int type);
XPLM_API void XPLMDestroyProbe(XPLMProbeRef probe);
XPLM_API int XPLMProbeTerrainXYZ(XPLMProbeRef probe, float x, float y, float z, XPLMProbeInfo_t* info);
XPLM_API void XPLMLoadObjectAsync(const char* path, XPLMObjectLoaded_f callback, void* refcon);
XPLM_API void XPLMUnloadObject(XPLMObjectRef object);

XPLM_API XPLMInstanceRef XPLMCreateInstance(XPLMObjectRef object, const char** datarefs);
XPLM_API void XPLMDestroyInstance(XPLMInstanceRef instance);
XPLM_API void XPLMInstanceSetPosition(XPLMInstanceRef instance, const XPLMDrawInfo_t* position, const float* data);

XPLM_API XPLMFlightLoopID XPLMCreateFlightLoop(XPLMCreateFlightLoop_t* params);
XPLM_API void XPLMDestroyFlightLoop(XPLMFlightLoopID loop);
XPLM_API void XPLMScheduleFlightLoop(XPLMFlightLoopID loop, float interval, int relativeToNow);
