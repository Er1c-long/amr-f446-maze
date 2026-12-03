#include <stdio.h>
#include <stdint.h>

extern volatile uint32_t test_result[52];
extern volatile uint32_t test_done;
void run_tests(void);

int main(void)
{
    run_tests();
    unsigned failed = 0;
    for (unsigned check = 0; check < 52; ++check) {
        if (test_result[check]) {
            printf("Failed check %u: %u\n", check, (unsigned)test_result[check]);
            ++failed;
        }
    }
    printf("%u/52 checks passed on host GCC\n", 52 - failed);
    return (test_done == 0x50415353 && failed == 0) ? 0 : 1;
}
