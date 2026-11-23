#include "rescue/app.h"
extern const app_config_t rescue_profile;

int main(void)
{
    static rescue_app_t app;
    app_init(&app, &rescue_profile);
    for (;;)
        app_poll(&app);
}
