#ifndef _BSD_DEV_RUBY_PROBE_H_
#define _BSD_DEV_RUBY_PROBE_H_

#if defined(ARM64_BOARD_CONFIG_SWEET)
int ruby_probe_init(void);
int ruby_probe_cmd(char *line);
#endif

#endif /* _BSD_DEV_RUBY_PROBE_H_ */
