#include <stdio.h>
#include <string.h>
#include <rcutils/error_handling.h>

int main(void)
{
    rcutils_error_string_t value = rcutils_get_error_string();
    int terminated = memchr(value.str, 0, sizeof(value.str)) != NULL;
    int correct = terminated && (sizeof(value.str) == 1 ? value.str[0] == '\0' :
                                 strcmp(value.str, "error not set") == 0);
    printf("{\"type\":\"result\",\"buffer_size\":%zu,\"terminated\":%s}\n",
           sizeof(value.str), terminated ? "true" : "false");
    return correct ? 0 : 1;
}
