# MALIB v1.3.0とRTKLIB EXの正解データを作る。使い方はREADME.mdを参照。
WORK ?= $(CURDIR)/work
SEED ?=
PY   := $(WORK)/venv/bin/python -I
MALIB := $(WORK)/malib-base

.PHONY: all build data options golden golden-func golden-decode golden-rt golden-ex verify threshold
all: golden-func golden-decode golden golden-rt golden-ex options
	$(MAKE) --no-print-directory verify

build:
	scripts/build_malib.sh $(WORK) base
$(WORK)/venv/.done: data/requirements.txt
	python3 -m venv $(WORK)/venv
	$(WORK)/venv/bin/pip install -q --disable-pip-version-check --require-hashes -r data/requirements.txt
	touch $@
data: build $(WORK)/venv/.done
	$(PY) scripts/fetch_data.py $(WORK)/data $(MALIB) $(if $(SEED),--seed $(SEED))
options: build
	python3 -I scripts/gen_options.py $(MALIB) $(WORK)/tmp options
golden-func: build
	scripts/make_func_golden.sh $(MALIB) $(WORK)/tmp $(WORK)/golden-func
golden-decode: data
	scripts/make_decode_golden.sh $(MALIB) $(WORK)/tmp $(WORK)/data $(WORK)/golden-decode
golden: data
	python3 -I scripts/make_golden.py $(MALIB) $(WORK)/data $(WORK)/golden
golden-rt: data
	python3 -I scripts/make_rt_golden.py $(MALIB) $(WORK)/data $(WORK)/golden-rt
golden-ex: data
	scripts/build_ex.sh $(WORK)
	scripts/make_ex_golden.sh $(WORK)/rtklib-ex $(WORK)/tmp $(WORK)/data $(WORK)/golden-ex
# 作った正解データが、記録したSHA-256と一致するか確かめる
verify:
	@for k in golden golden-func golden-decode golden-rt golden-ex; do \
	  (cd $(WORK)/$$k && sha256sum --quiet -c $(CURDIR)/expected/$$k.sha256) && echo "$$k: 一致" || exit 1; done
# RTKの合格基準の計測(ビルド条件と数学関数を変えたMALIBどうしの差)
threshold: data golden
	for v in o2 fma fast; do MALIB_MIRROR=file://$(MALIB) scripts/build_malib.sh $(WORK) $$v && \
	  python3 -I scripts/make_golden.py $(WORK)/malib-$$v $(WORK)/data $(WORK)/var/$$v --only rtk,code,state,ppp; done
	python3 -I scripts/make_golden.py $(MALIB) $(WORK)/data $(WORK)/var/native --only rtk,code,state,ppp --libm native
	for v in o2 native fma fast; do echo "== $$v"; python3 scripts/compare_pos.py $(WORK)/golden $(WORK)/var/$$v --limit 0.5 || echo '基準を外れたものがある'; done
