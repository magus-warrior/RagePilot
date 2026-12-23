"""Opt-in desktop test shim. Leave native comma imports alone."""
import platform

if platform.machine().lower() in ('x86_64', 'amd64', 'i386', 'i686'):
  import armshim  # noqa: F401
