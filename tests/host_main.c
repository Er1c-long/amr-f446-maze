#include <stdio.h>
#include <stdint.h>

extern volatile uint32_t test_result[51];
extern volatile uint32_t test_done;
void run_tests(void);

int main(void)
{
    run_tests();
    unsigned failed = 0;
    for (unsigned check = 0; check < 51; ++check) {
        if (test_result[check]) {
            printf("Failed check %u: %u\n", check, (unsigned)test_result[check]);
            ++failed;
        }
    }
    printf("%u/51 checks passed on host GCC\n", 51 - failed);
    return (test_done == 0x50415353 && failed == 0) ? 0 : 1;
}
