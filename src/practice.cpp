// 过程是这样的: plugin扫描所有的包，发现了这个hero_....这个包的xml 文件里有对控制器 的描述，
// 并且指向了一个 xml 文件hero_chassis_controller_plugins.xml   
// 在lunch 文件启动的时候 我用swaner 加载一个 控制器 名字是"name"
// plugin 扫描所有的包 发现了莫个包的xml 注册的名字 是"name" -> hero_chassis_controller_plugins.xml
// hero_chassis_controller_plugins.xml 记录了.so 文件的位置 
// plugin 通过这个.so 文件实例化这个controller 类 加载进入 Controller manager 里面s