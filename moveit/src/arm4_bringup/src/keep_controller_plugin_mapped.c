#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdio.h>
#include <string.h>

void *dlopen(const char *path, int flags)
{
    void *(*next_dlopen)(const char *, int) = dlsym(RTLD_NEXT, "dlopen");
    if (!next_dlopen) {
        return NULL;
    }
    if (path) {
        const char *name = strrchr(path, '/');
        name = name ? name + 1 : path;
        if (strcmp(name, "libmoveit_simple_controller_manager.so") == 0 ||
            strcmp(name, "libmoveit_move_group_default_capabilities.so") == 0) {
            flags |= RTLD_NODELETE;
            fprintf(stderr, "ARM4: retain %s through process teardown\n", name);
        }
    }
    return next_dlopen(path, flags);
}
