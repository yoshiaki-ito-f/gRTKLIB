package rtserver

import "github.com/yoshiaki-ito-f/gRTKLIB/internal/eventlog"

// Log と Level は、測位中の知らせ。
type (
	Log   = eventlog.Log
	Level = eventlog.Level
)

const (
	Error   = eventlog.Error
	Warning = eventlog.Warning
	Info    = eventlog.Info
)
