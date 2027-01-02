// Package config は、MALIB と同じ書式の設定ファイルを読み書きし、
// 型付きの設定として渡す。
//
// 項目名、列挙値、既定値、単位は options.json が正本で、Go の構造体の各欄とは
// opt タグで結び付ける。タグの {} は、配列の each タグに並べた名前に置き換わる。
package config

import (
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
)

// Config は設定の全項目。角度は、名前か注釈に「度」とあるもの以外はラジアン。
type Config struct {
	Mode      PosMode   `opt:"pos1-posmode"`
	NumFreq   int       `opt:"pos1-frequency"` // 使う周波数の数
	Direction Direction `opt:"pos1-soltype"`
	Dynamics  Dynamics  `opt:"pos1-dynamics"`
	Subopt    SubMode   `opt:"pos1-subopt"`
	Tide      TideMode  `opt:"pos1-tidecorr"`
	Iono      IonoMode  `opt:"pos1-ionoopt"`
	Trop      TropMode  `opt:"pos1-tropopt"`
	TropMap   TropMap   `opt:"pos1-tropmapf"` // 対流圏の写像関数。MALIB に無い項目
	Eph       EphMode   `opt:"pos1-sateph"`

	Systems   gnss.System     `opt:"pos1-navsys"`
	ExclSats  SatOverrides    `opt:"pos1-exclsats"`
	ElMask    float64         `opt:"pos1-elmask,rad"`
	SNRMaskOn [2]bool         `opt:"pos1-snrmask_{}" each:"r,b"` // 移動局、基準局
	SNRMask   [3]gnss.SNRMask `opt:"pos1-snrmask_{}" each:"L1,L2,L5"`
	SNRWeight [5]SNRWeight    `each:"gps,glo,gal,qzs,bds"`

	SatPCV      bool    `opt:"pos1-posopt1"` // 衛星アンテナの位相特性
	RcvPCV      bool    `opt:"pos1-posopt2"` // 受信アンテナの位相特性
	Windup      Windup  `opt:"pos1-posopt3"`
	RejEclipse  bool    `opt:"pos1-posopt4"` // 食の間の GPS Block IIA を除く
	RAIM        bool    `opt:"pos1-posopt5"` // 故障衛星の検出と除外
	ClockJump   bool    `opt:"pos1-posopt6"` // 受信機時計の日跨ぎの飛びを補正する
	ClockJumpDt float64 `opt:"stats-clkjump"`

	AR      Ambiguity
	Signals Signals
	Bias    Bias
	Noise   Noise
	Clock   ClockModel

	MaxAge    float64    `opt:"pos2-maxage"`    // 基準局データと補正の古さの上限(s)
	SlipThres float64    `opt:"pos2-slipthres"` // サイクルスリップのしきい値(m)
	MaxInno   float64    `opt:"pos2-rejionno"`  // 残差の上限(m)
	MaxGDOP   float64    `opt:"pos2-rejgdop"`
	NumIter   int        `opt:"pos2-niter"`
	BaseLen   float64    `opt:"pos2-baselen"` // 移動基線の長さ(m)
	BaseSig   float64    `opt:"pos2-basesig"` // その標準偏差(m)
	NLOS      bool       `opt:"pos2-nlos"`    // 相対測位で、反射波の衛星を見つけて除く。MALIB に無い項目
	NoChiTest bool       `opt:"pos2-ign_chierr"`
	Interval  float64    `opt:"pos2-tint"`
	MaskObj   string     `opt:"pos2-maskobj"`
	Antenna   [2]Antenna `each:"1,2"` // 移動局、基準局
	MaxAveEp  int        `opt:"ant2-maxaveep"`
	InitRst   bool       `opt:"ant2-initrst"`

	InterpBase bool      `opt:"misc-timeinterp"`
	RnxOpt     [2]string `opt:"misc-rnxopt{}" each:"1,2"`
	PPPOpt     string    `opt:"misc-pppopt"`
	RTCMOpt    string    `opt:"misc-rtcmopt"`
	SBASSat    int       `opt:"misc-sbasatsel"`

	Output Output
	Files  Files
	INS    INS
	Server Server
}

// SNRWeight は、1つの系の、信号強度による観測誤差の重み。
// 欄の並びは gnss.SNRWeight と同じで、そのまま変換できる。
type SNRWeight struct {
	Margin    float64                    `opt:"pos1-snrwmargin_{}"`
	Ratio     float64                    `opt:"pos1-snrweratio_{}"`
	Threshold [gnss.MaxBands][17]float64 `opt:"pos1-snrwthres_{}"`
}

// Weight は系 sys の重みを返す。設定のない系なら nil。
func (c *Config) Weight(sys gnss.System) *gnss.SNRWeight {
	for i, s := range weightSystems {
		if s == sys {
			return (*gnss.SNRWeight)(&c.SNRWeight[i])
		}
	}
	return nil
}

var weightSystems = [5]gnss.System{gnss.GPS, gnss.GLONASS, gnss.Galileo, gnss.QZSS, gnss.BeiDou}

// Selection は衛星の選択条件を返す。
func (c *Config) Selection() *gnss.Selection {
	return &gnss.Selection{Systems: c.Systems, Override: c.ExclSats}
}

// SatOverrides は衛星ごとの除外と強制使用。添字は gnss.Sat。
type SatOverrides [gnss.MaxSat + 1]gnss.Override

// Ambiguity は整数アンビギュイティの決定に関する設定。
type Ambiguity struct {
	Mode       ARMode      `opt:"pos2-armode"`
	IonoCorr   bool        `opt:"pos2-ionocorr"` // PPP-AR で広域電離層補正を使う
	Glonass    bool        `opt:"pos2-gloarmode"`
	BeiDou     bool        `opt:"pos2-bdsarmode"`
	Systems    gnss.System `opt:"pos2-arsys"`
	Cascade    bool        `opt:"pos2-car"`
	Ratio      float64     `opt:"pos2-arthres"`
	Threshold  [4]float64  `opt:"pos2-arthres{}" each:"1,2,3,4"`
	CascadeThr [2]float64  `opt:"pos2-carthres{}" each:"1,2"`
	MinLock    int         `opt:"pos2-arlockcnt"`
	ElMask     float64     `opt:"pos2-arelmask,rad"`
	MinFix     int         `opt:"pos2-arminfix"`
	MaxIter    int         `opt:"pos2-armaxiter"`
	ElMaskHold float64     `opt:"pos2-elmaskhold,rad"`
	MaxOut     int         `opt:"pos2-aroutcnt"`
	Partial    bool        `opt:"pos2-arpartial"` // 相対測位で、一部の衛星だけの整数も使う。MALIB に無い項目
	Session    bool        `opt:"pos2-arsession"` // スタティックの最後に、区間全体の整数を1組に決める。MALIB に無い項目
}

// Signals は、衛星の世代ごとに PPP で使う信号の組。値は options.json の番号。
type Signals struct {
	GPSIIRM  GPSSignals    `opt:"pos2-siggpsIIR-M"`
	GPSIIF   GPSSignals    `opt:"pos2-siggpsIIF"`
	GPSIIIA  GPSSignals    `opt:"pos2-siggpsIIIA"`
	Galileo  GalSignals    `opt:"pos2-siggal"`
	QZS1     QZSSignals    `opt:"pos2-sigqzs1_2"`
	QZS2A    QZSSignals    `opt:"pos2-sigqzs2A"`
	QZS3     QZSSignals    `opt:"pos2-sigqzs3"`
	BeiDou2  BeiDouSignals `opt:"pos2-sigbds2"`
	BeiDou3  BeiDouSignals `opt:"pos2-sigbds3"`
	BDS2Bias bool          `opt:"pos2-bds2bias"` // BeiDou-2 の仰角依存の偏りを補正する
}

// Bias は衛星の符号バイアスと位相バイアスの取得元。
type Bias struct {
	Code        BiasSource `opt:"pos2-pppsatcb"`
	Phase       BiasSource `opt:"pos2-pppsatpb"`
	Uncorrected int        `opt:"pos2-uncorrbias"`
	MaxAge      float64    `opt:"pos2-maxbiasdt"` // BIAS-SINEX と FCB の有効期限(s)
}

// ClockModel は受信機時計の状態の持ち方。
type ClockModel struct {
	Estimate  bool       `opt:"pos2-clkopt"`
	Drift     bool       `opt:"pos2-clkdopt"`
	StdOffset float64    `opt:"stats-stdclko"` // MALIB v1.3.0 では計算に使われない
	StdDrift  float64    `opt:"stats-stdclkd"`
	PrnDrift  float64    `opt:"stats-prnclkd"`
	Prn       [7]float64 `opt:"stats-prnclk_{}" each:"gps,glo,gal,qzs,bds,irn,bds2"` // 添字は System.ClockIndex
	Stability float64    `opt:"stats-clkstab"`
}

// Noise は観測誤差、状態の初期分散、過程雑音。
type Noise struct {
	URARatio  float64    `opt:"stats-uraratio"`
	CodePhase [2]float64 `opt:"stats-eratio{}" each:"1,2"` // 擬似距離と搬送波位相の誤差の比
	Phase     float64    `opt:"stats-errphase"`
	PhaseEl   float64    `opt:"stats-errphaseel"`
	PhaseBL   float64    `opt:"stats-errphasebl"`
	Doppler   float64    `opt:"stats-errdoppler"`
	StdBias   float64    `opt:"stats-stdbias"`
	StdIono   float64    `opt:"stats-stdiono"`
	StdTrop   float64    `opt:"stats-stdtrop"`
	PrnBias   float64    `opt:"stats-prnbias"`
	PrnIono   float64    `opt:"stats-prniono"`
	PrnTrop   float64    `opt:"stats-prntrop"`
	PrnAccelH float64    `opt:"stats-prnaccelh"`
	PrnAccelV float64    `opt:"stats-prnaccelv"`
	PrnPos    float64    `opt:"stats-prnpos"`
	PrnIFB    float64    `opt:"stats-prnifb"`
}

// Antenna はアンテナの位置と種類。
type Antenna struct {
	PosType PosType    `opt:"ant{}-postype"`
	Pos     [3]float64 `opt:"ant{}-pos1,ant{}-pos2,ant{}-pos3"` // PosLLH なら緯度(度)、経度(度)、高さ(m)
	Type    string     `opt:"ant{}-anttype"`
	Delta   coord.ENU  `opt:"ant{}-antdele,ant{}-antdeln,ant{}-antdelu"`
}

// Fixed は、座標が直接与えられていれば ECEF の位置を返す。
func (a *Antenna) Fixed() (r coord.ECEF, ok bool) {
	switch a.PosType {
	case PosLLH:
		return coord.Geodetic{Lat: a.Pos[0] * coord.Deg, Lon: a.Pos[1] * coord.Deg, H: a.Pos[2]}.ECEF(), true
	case PosXYZ:
		return a.Pos, true
	}
	return r, false
}

// Output は解の出力の設定。
type Output struct {
	Format       SolFormat        `opt:"out-solformat"`
	Header       bool             `opt:"out-outhead"`
	OptionHeader bool             `opt:"out-outopt"`
	Velocity     bool             `opt:"out-outvel"`
	TimeSys      TimeSys          `opt:"out-timesys"`
	Calendar     bool             `opt:"out-timeform"` // 偽なら GPS週と秒
	TimeDigits   int              `opt:"out-timendec"`
	DMS          bool             `opt:"out-degform"`
	Sep          string           `opt:"out-fieldsep"`
	Single       bool             `opt:"out-outsingle"` // 失敗時に単独測位の解を出す
	MaxStd       float64          `opt:"out-maxsolstd"`
	Geodetic     bool             `opt:"out-height"` // 標高を出す。偽なら楕円体高
	Geoid        coord.GeoidModel `opt:"out-geoid"`
	StaticSingle bool             `opt:"out-solstatic"`             // スタティックで最後の1解だけを出す
	NMEAInterval [2]float64       `opt:"out-nmeaintv{}" each:"1,2"` // RMC と GGA、GSA と GSV(s)。負なら出さない
	Stat         StatLevel        `opt:"out-outstat"`
}

// Files は入出力ファイルのパス。
type Files struct {
	SatAnt   string `opt:"file-satantfile"`
	RcvAnt   string `opt:"file-rcvantfile"`
	StaPos   string `opt:"file-staposfile"`
	Geoid    string `opt:"file-geoidfile"`
	Iono     string `opt:"file-ionofile"`
	DCB      string `opt:"file-dcbfile"`
	EOP      string `opt:"file-eopfile"`
	BLQ      string `opt:"file-blqfile"`
	ElMask   string `opt:"file-elmaskfile"` // MALIB v1.3.0 では使われない
	TempDir  string `opt:"file-tempdir"`
	SolStat  string `opt:"file-solstatfile"` // MALIB v1.3.0 では使われない
	Trace    string `opt:"file-tracefile"`
	FCB      string `opt:"file-fcbfile"`
	BIA      string `opt:"file-biafile"`
	Mask     string `opt:"file-maskfile"`
	ExclSats string `opt:"file-exclsatsfile"`
	Filter   string `opt:"file-pppkf"`
}

// INS は後続で扱う INS 統合の設定。値を保つだけで、まだ使わない。
type INS struct {
	DRInterval float64    `opt:"pos1-drint"`
	Interval   float64    `opt:"pos2-insint"`
	Reset      float64    `opt:"pos2-insreset"`
	MaxDist    float64    `opt:"pos2-maxdist"`
	StdAtt     float64    `opt:"stats-stdatt"`
	StdVel     float64    `opt:"stats-stdvel"`
	StdPos     float64    `opt:"stats-stdpos"`
	StdAccBias float64    `opt:"stats-stdaccb"`
	StdGyrBias float64    `opt:"stats-stdgyrob"`
	PrnAcc     float64    `opt:"stats-prnaccn"`
	PrnGyr     float64    `opt:"stats-prngyron"`
	PrnAccBias float64    `opt:"stats-prnaccb"`
	PrnGyrBias float64    `opt:"stats-prngyrob"`
	Antenna    [3]float64 `opt:"ant1-antimu{}" each:"x,y,z"`
	Rotation   [3]float64 `opt:"ant1-rotimu{}" each:"x,y,z"`
	MaxDR      float64    `opt:"misc-maxdrtr"`
}

// Server は rtkrcv 固有の設定。
type Server struct {
	Password      string       `opt:"console-passwd"`
	ConsoleTime   int          `opt:"console-timetype"`
	ConsoleFormat int          `opt:"console-soltype"`
	ConsoleFlags  int          `opt:"console-solflag"`
	Input         [4]InStream  `each:"1,2,3,4"` // 移動局、基準局、補正情報 1、2
	Output        [2]OutStream `each:"1,2"`
	Log           [4]LogStream `each:"1,2,3,4"`
	NMEAReq       NMEARequest  `opt:"inpstr2-nmeareq"`
	NMEAPos       [3]float64   `opt:"inpstr2-nmealat,inpstr2-nmealon,inpstr2-nmeahgt"` // 度、度、m
	Cycle         int          `opt:"misc-svrcycle"`                                   // ms
	Timeout       int          `opt:"misc-timeout"`                                    // ms
	Reconnect     int          `opt:"misc-reconnect"`                                  // ms
	NMEACycle     int          `opt:"misc-nmeacycle"`                                  // ms
	BufferSize    int          `opt:"misc-buffsize"`                                   // バイト
	NavMsg        int          `opt:"misc-navmsgsel"`
	Proxy         string       `opt:"misc-proxyaddr"`
	SwapMargin    int          `opt:"misc-fswapmargin"` // s
	StartCmd      string       `opt:"misc-startcmd"`
	StopCmd       string       `opt:"misc-stopcmd"`
	CmdFile       [4]string    `opt:"file-cmdfile{}" each:"1,2,3,4"`
}

// InStream は入力ストリーム。
type InStream struct {
	Type   StreamType  `opt:"inpstr{}-type"`
	Path   string      `opt:"inpstr{}-path"`
	Format InputFormat `opt:"inpstr{}-format"`
	SSR    SSRRole     `opt:"inpstr{}-ssr"`
}

// OutStream は解の出力ストリーム。
type OutStream struct {
	Type   StreamType `opt:"outstr{}-type"`
	Path   string     `opt:"outstr{}-path"`
	Format SolFormat  `opt:"outstr{}-format"`
}

// LogStream は受信したままのデータの記録先。
type LogStream struct {
	Type StreamType `opt:"logstr{}-type"`
	Path string     `opt:"logstr{}-path"`
}
