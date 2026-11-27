import omni.ext


# Functions and vars are available to other extension as usual in python: `example.python_ext.some_public_function(x)`
def some_public_function(x: int):
    print("[bipedal_locomotion] some_public_function was called with x: ", x)
    return x**x


# Any class derived from `omni.ext.IExt` in top level module (defined in `python.modules` of `extension.toml`) will be
# instantiated when extension gets enabled and `on_startup(ext_id)` will be called. Later when extension gets disabled
# on_shutdown() is called.
class ExampleExtension(omni.ext.IExt):
    # ext_id is current extension id. It can be used with extension manager to query additional information, like where
    # this extension is located on filesystem.
    def on_startup(self, ext_id):
        print("[bipedal_locomotion] startup")

        self._count = 0

        self._window = omni.ui.Window("My Window", width=300, height=300) # 创建UI窗口
        with self._window.frame: # 把下面创建的UI控件放进窗口的内容区域
            with omni.ui.VStack():  # 创建垂直布局容器，里面的控件会垂直排列
                label = omni.ui.Label("") # 标签

                def on_click(): # 按键点击回调
                    self._count += 1
                    label.text = f"count: {self._count}" # 更新界面

                def on_reset():  #reset按钮点击回调
                    self._count = 0
                    label.text = "empty"

                on_reset()

                with omni.ui.HStack():  # 进入水平布局区域
                    omni.ui.Button("Add", clicked_fn=on_click)  # 创建按键
                    omni.ui.Button("Reset", clicked_fn=on_reset)

    def on_shutdown(self):  #扩展被禁用时调用
        print("[bipedal_locomotion] shutdown")
