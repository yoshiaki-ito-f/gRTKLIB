package config

// 列挙値の番号は MALIB と同じ。名前との対応は options.json にある。
type (
	PosMode       int // 測位モード
	Direction     int // 処理の向き
	Dynamics      int // 受信機の動きのモデル
	SubMode       int // RTK の補正の与え方
	TideMode      int // 潮汐の補正
	IonoMode      int // 電離層の扱い
	TropMode      int // 対流圏の扱い
	TropMap       int // 対流圏の写像関数
	EphMode       int // 衛星の軌道と時計
	Windup        int // 位相の巻き込み
	ARMode        int // アンビギュイティの決め方
	GPSSignals    int
	GalSignals    int
	QZSSignals    int
	BeiDouSignals int
	BiasSource    int // バイアスの取得元
	PosType       int // アンテナ位置の与え方
	SolFormat     int // 解の書式
	TimeSys       int // 時刻系
	StatLevel     int // 統計の出力
	StreamType    int
	InputFormat   int
	SSRRole       int // 補正情報の主系と副系
	NMEARequest   int
)

const (
	Single PosMode = iota
	DGPS
	Kinematic
	Static
	MovingBase
	FixedPos
	PPPKinematic
	PPPStatic
	PPPFixed
)

// PPP は PPP のモードかどうかを返す。
func (m PosMode) PPP() bool { return m >= PPPKinematic && m <= PPPFixed }

// Relative は基準局を使うモードかどうかを返す。
func (m PosMode) Relative() bool { return m >= DGPS && m <= FixedPos }

const (
	Forward Direction = iota
	Backward
	Combined
)

const (
	NoDynamics Dynamics = iota
	Accel
	DynINS // 後続
)

const (
	SubOff  SubMode = 0
	SubBrdc SubMode = 1
	SubRT   SubMode = 4
)

const (
	TideOff TideMode = iota
	TideSolid
	TideOcean // 固体潮汐と海洋荷重
)

const (
	IonoOff IonoMode = iota
	IonoBroadcast
	IonoSBAS // 後続
	IonoFree
	IonoEstimate
	IonoIONEX
	IonoQZSS
)

const (
	TropOff TropMode = iota
	TropSaastamoinen
	TropSBAS // 後続
	TropZTD
	TropZTDGrad
)

const (
	TropNMF TropMap = iota // Niell
	TropGMF                // 全球写像関数
)

// Estimated は対流圏遅延を推定するかどうかを返す。
func (m TropMode) Estimated() bool { return m == TropZTD || m == TropZTDGrad }

const (
	EphBroadcast EphMode = iota
	EphPrecise
	EphSBAS   // 後続
	EphSSRAPC // SSR、アンテナ位相中心
	EphSSRCOM // SSR、重心
)

const (
	WindupOff Windup = iota
	WindupOn
	WindupPrecise // MALIB v1.3.0 では WindupOn と同じ計算
)

const (
	AROff ARMode = iota
	ARContinuous
	ARInstantaneous
	ARFixHold
)

const (
	GPSL1CAL2P GPSSignals = iota
	GPSL1CAL2C
	GPSL1CAL5
	GPSL1CAL2 // L2P と L2C のうち観測のある方
	GPSL1CAL2PL5
	GPSL1CAL2CL5
)

const (
	GalE1E5a GalSignals = iota
	GalE1E5b
	GalE1E5aE5b
	GalE1E5aE5bE6
)

const (
	QZSL1CL5 QZSSignals = iota
	QZSL1CAL2C
	QZSL1CBL5
	QZSL1CL5L2C
	QZSL1CAL2CL5
	QZSL1CBL2CL5
)

const (
	BDSB1IB3I   BeiDouSignals = 0
	BDSB1IB2    BeiDouSignals = 1 // BeiDou-2 は B2I、BeiDou-3 は B2a
	BDSB1IB3IB2 BeiDouSignals = 2
	BDSB1CB2a   BeiDouSignals = 9
)

const (
	BiasAuto BiasSource = iota
	BiasL6E
	BiasSINEX
	BiasFile // 符号は DCB、位相は FCB
	BiasRTCM
)

const (
	PosLLH PosType = iota
	PosXYZ
	PosSingle
	PosFile
	PosRINEX
	PosRTCM
	PosRaw
)

const (
	FormatLLH SolFormat = iota
	FormatXYZ
	FormatENU
	FormatNMEA
	FormatStat // ストリームへの出力だけ
)

const (
	GPST TimeSys = iota
	UTC
	JST
)

const (
	StatOff StatLevel = iota
	StatState
	StatResidual
)

const (
	StreamOff      StreamType = 0
	StreamSerial   StreamType = 1
	StreamFile     StreamType = 2
	StreamTCPSvr   StreamType = 3
	StreamTCPCli   StreamType = 4
	StreamNTRIPSvr StreamType = 5
	StreamNTRIPCli StreamType = 6
	StreamNTRIPCas StreamType = 9
	StreamUDPSvr   StreamType = 10 // 受信だけ
	StreamUDPCli   StreamType = 11 // 送信だけ
)

const (
	InputRTCM3 InputFormat = 1
	InputBINEX InputFormat = 10
	InputSP3   InputFormat = 14
	InputStat  InputFormat = 20
	InputL6    InputFormat = 21
)

const (
	SSRMain SSRRole = 0
	SSRSub  SSRRole = 1
	SSROff  SSRRole = -1
)

const (
	NMEAOff NMEARequest = iota
	NMEALatLon
	NMEASingle
)
