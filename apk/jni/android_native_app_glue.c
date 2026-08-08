#include "android_native_app_glue.h"
#include <android/log.h>
#include <stdlib.h>
#include <unistd.h>

#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, "SAEG", __VA_ARGS__)

static void free_saved_state(struct android_app* app) {
    pthread_mutex_lock(&app->mutex);
    if (app->savedState) {
        free(app->savedState);
        app->savedState = NULL;
        app->savedStateSize = 0;
    }
    pthread_mutex_unlock(&app->mutex);
}

int8_t android_app_read_cmd(struct android_app* app) {
    int8_t cmd;
    if (read(app->msgread, &cmd, sizeof(cmd)) == sizeof(cmd)) {
        switch (cmd) {
            case APP_CMD_SAVE_STATE:
                free_saved_state(app);
                break;
        }
        return cmd;
    }
    return -1;
}

void android_app_pre_exec_cmd(struct android_app* app, int8_t cmd) {
    switch (cmd) {
        case APP_CMD_INPUT_CHANGED:
            pthread_mutex_lock(&app->mutex);
            if (app->inputQueue != NULL) AInputQueue_detachLooper(app->inputQueue);
            pthread_mutex_unlock(&app->mutex);
            break;
        case APP_CMD_INIT_WINDOW:
            pthread_mutex_lock(&app->mutex);
            app->activityState = 0;
            pthread_cond_broadcast(&app->cond);
            pthread_mutex_unlock(&app->mutex);
            break;
        case APP_CMD_RESUME:
        case APP_CMD_START:
        case APP_CMD_PAUSE:
        case APP_CMD_STOP:
            pthread_mutex_lock(&app->mutex);
            app->activityState = cmd;
            pthread_cond_broadcast(&app->cond);
            pthread_mutex_unlock(&app->mutex);
            break;
        case APP_CMD_SAVE_STATE:
            pthread_mutex_lock(&app->mutex);
            app->stateSaved = 1;
            pthread_cond_broadcast(&app->cond);
            pthread_mutex_unlock(&app->mutex);
            break;
        case APP_CMD_DESTROY:
            app->destroyRequested = 1;
            break;
    }
}

void android_app_post_exec_cmd(struct android_app* app, int8_t cmd) {
    switch (cmd) {
        case APP_CMD_TERM_WINDOW:
            pthread_mutex_lock(&app->mutex);
            app->activityState = 0;
            pthread_cond_broadcast(&app->cond);
            pthread_mutex_unlock(&app->mutex);
            break;
        case APP_CMD_RESUME:
        case APP_CMD_START:
        case APP_CMD_PAUSE:
        case APP_CMD_STOP:
            pthread_mutex_lock(&app->mutex);
            app->activityState = cmd;
            pthread_cond_broadcast(&app->cond);
            pthread_mutex_unlock(&app->mutex);
            break;
    }
}

void android_app_write_cmd(struct android_app* app, int8_t cmd) {
    if (write(app->msgwrite, &cmd, sizeof(cmd)) != sizeof(cmd)) {
        LOGI("Failure writing android app cmd: %s", strerror(errno));
    }
}

void android_app_set_input(struct android_app* app, AInputQueue* inputQueue) {
    pthread_mutex_lock(&app->mutex);
    if (app->inputQueue != NULL) AInputQueue_detachLooper(app->inputQueue);
    app->inputQueue = inputQueue;
    if (app->inputQueue != NULL) AInputQueue_attachLooper(app->inputQueue, app->looper, LOOPER_ID_INPUT, NULL, &app->inputPollSource);
    pthread_mutex_unlock(&app->mutex);
}

static void* android_app_entry(void* param) {
    struct android_app* app = (struct android_app*)param;
    app->config = AConfiguration_new();
    AConfiguration_fromAssetManager(app->config, app->assetManager);
    app->cmdPollSource.id = LOOPER_ID_MAIN;
    app->cmdPollSource.app = app;
    app->cmdPollSource.process = NULL;
    app->inputPollSource.id = LOOPER_ID_INPUT;
    app->inputPollSource.app = app;
    app->inputPollSource.process = NULL;
    ALooper* looper = ALooper_prepare(ALOOPER_PREPARE_ALLOW_NON_CALLBACKS);
    ALooper_addFd(looper, app->msgread, LOOPER_ID_MAIN, ALOOPER_EVENT_INPUT, NULL, &app->cmdPollSource);
    app->looper = looper;
    pthread_mutex_lock(&app->mutex);
    app->running = 1;
    pthread_cond_broadcast(&app->cond);
    pthread_mutex_unlock(&app->mutex);
    android_main(app);
    android_app_write_cmd(app, APP_CMD_DESTROY);
    return NULL;
}

void ANativeActivity_onCreate(ANativeActivity* activity, void* savedState, size_t savedStateSize) {
    LOGI("Creating SAEG activity");
    struct android_app* app = (struct android_app*)malloc(sizeof(struct android_app));
    memset(app, 0, sizeof(struct android_app));
    activity->instance = app;
    app->assetManager = activity->assetManager;
    int msgpipe[2];
    if (pipe(msgpipe)) {
        LOGI("could not create pipe: %s", strerror(errno));
        return;
    }
    app->msgread = msgpipe[0];
    app->msgwrite = msgpipe[1];
    pthread_mutex_init(&app->mutex, NULL);
    pthread_cond_init(&app->cond, NULL);
    if (savedState) {
        app->savedState = malloc(savedStateSize);
        app->savedStateSize = savedStateSize;
        memcpy(app->savedState, savedState, savedStateSize);
    }
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    pthread_create(&app->thread, &attr, android_app_entry, app);
    pthread_mutex_lock(&app->mutex);
    while (!app->running) pthread_cond_wait(&app->cond, &app->mutex);
    pthread_mutex_unlock(&app->mutex);
    LOGI("SAEG activity ready");
}
