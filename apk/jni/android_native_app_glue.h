#pragma once
#include <android/native_activity.h>
#include <android/asset_manager.h>
#include <android/input.h>
#include <android/configuration.h>
#include <android/looper.h>
#include <poll.h>
#include <pthread.h>

#ifdef __cplusplus
extern "C" {
#endif

struct android_app;

typedef void (*android_app_cmd_callback)(struct android_app* app, int32_t cmd);
typedef int32_t (*android_input_event_callback)(struct android_app* app, AInputEvent* event);

enum {
    APP_CMD_INPUT_CHANGED,
    APP_CMD_INIT_WINDOW,
    APP_CMD_TERM_WINDOW,
    APP_CMD_WINDOW_RESIZED,
    APP_CMD_WINDOW_REDRAW_NEEDED,
    APP_CMD_CONTENT_RECT_CHANGED,
    APP_CMD_GAINED_FOCUS,
    APP_CMD_LOST_FOCUS,
    APP_CMD_CONFIG_CHANGED,
    APP_CMD_LOW_MEMORY,
    APP_CMD_START,
    APP_CMD_RESUME,
    APP_CMD_SAVE_STATE,
    APP_CMD_PAUSE,
    APP_CMD_STOP,
    APP_CMD_DESTROY,
};

enum {
    LOOPER_ID_MAIN = 1,
    LOOPER_ID_INPUT = 2,
    LOOPER_ID_USER = 3,
};

struct android_poll_source {
    int32_t id;
    struct android_app* app;
    void (*process)(struct android_app* app, struct android_poll_source* source);
};

typedef struct android_app {
    void* userData;
    android_app_cmd_callback onAppCmd;
    android_input_event_callback onInputEvent;
    AConfiguration* config;
    void* savedState;
    size_t savedStateSize;
    ALooper* looper;
    AInputQueue* inputQueue;
    ANativeWindow* window;
    int contentRectChanged;
    int activityState;
    int destroyRequested;

    // private
    pthread_mutex_t mutex;
    pthread_cond_t cond;
    int msgread;
    int msgwrite;
    pthread_t thread;
    struct android_poll_source cmdPollSource;
    struct android_poll_source inputPollSource;
    int running;
    int stateSaved;
    int initialized;
    AAssetManager* assetManager;
    char* curSavedState;
    size_t curSavedStateSize;
} android_app;

void android_app_write_cmd(struct android_app* app, int8_t cmd);
void android_app_set_input(struct android_app* app, AInputQueue* inputQueue);

#ifdef __cplusplus
}
#endif

extern void android_main(struct android_app* app);
