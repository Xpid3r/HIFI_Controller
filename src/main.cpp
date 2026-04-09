#include "App.h"

extern "C" void app_main(void) {
    static App app;
    app.start();
}
